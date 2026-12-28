/* Shared C99/C++11 queue. Dispatch only on the polling thread, never in an ISR.
 * The platform provides tasks_write, tasks_poll and tasks_now. */
#include <math.h>
#include <string.h>

typedef struct {
    volatile uint16_t id;
    volatile uint8_t process;
    volatile uint8_t notice;
    volatile uint8_t received;
} DFQueueSlot;

static DFQueueSlot q_slots[DF_QUEUE_MAX_TASKS];
static volatile uint16_t q_query_id;
static volatile uint8_t q_query_process;
static volatile uint8_t q_expected_notice; /* 非零时等待握手应答，收到匹配帧后清零。 */
static volatile uint8_t q_enabled;
static uint8_t q_stop_notice; /* 整队中止与单条任务终态分开记录。 */
static uint16_t q_version;
static uint16_t q_next;
static const char *q_error = TASK_ERROR("none");
static uint8_t q_last_notice;

const char *DFQueue_LastError(void) { return q_error; }
uint8_t DFQueue_LastNotice(void) { return q_last_notice; }

/* 管理帧：0查能力、7查下一ID、5查指定结果、4取消。 */
static uint8_t q_manage(uint8_t operation, uint16_t id)
{
    uint8_t payload[3] = { operation, (uint8_t)id, (uint8_t)(id >> 8) };
    return tasks_write(2,0x85,payload,operation == 5 ? 3 : 1);
}

void DFQueue_Receive(const uint8_t *payload, uint8_t length)
{
    uint8_t i;
    uint16_t id;
    if (length != 4) return;
    id = (uint16_t)payload[2] | ((uint16_t)payload[3] << 8);
    if (payload[1] == 0x21 || payload[1] == 0x28) {
        /* 查能力返回版本，查编号返回下一可用 ID。迟到的握手回包不能覆盖结果。 */
        if (payload[1] != q_expected_notice) return;
        q_query_id = id;
        q_query_process = payload[0];
        q_expected_notice = 0;
        return;
    }
    if (!q_enabled) return;
    if (!id) {
        /* 只有整队取消、里程计异常、超时会中止等待。空位回复及正常队尾不结算任何 ID。 */
        if (payload[0] == 255 && (payload[1] == 0x12 || payload[1] == 0x22 || payload[1] == 0x23)) {
            for (i = 0; i < DF_QUEUE_MAX_TASKS; i++) {
                if (q_slots[i].id && (!q_slots[i].received || q_slots[i].process != 255 || q_slots[i].notice == 0x11)) {
                    q_stop_notice = payload[1];
                    break;
                }
            }
        }
        return;
    }
    for (i = 0; i < DF_QUEUE_MAX_TASKS; i++) {
        if (q_slots[i].id != id) continue;
        /* 0x11 表示队列满，允许用原 ID 重试。其余已确认状态不能被迟到帧回退。 */
        if (q_slots[i].received && q_slots[i].notice != 0x11) {
            if (q_slots[i].process == 255) return;                 /* 保留首次终态 */
            if (payload[1] == 0x10 || payload[1] == 0x11) return; /* 已入队 */
            if (q_slots[i].notice == 0x25 && payload[0] != 255) return; /* 微调只等终态 */
        }
        q_slots[i].process = payload[0];
        q_slots[i].notice = payload[1];
        q_slots[i].received = 1;
        return;
    }
}

static uint8_t q_query(uint8_t operation, uint8_t expected_notice)
{
    uint8_t attempt;
    uint32_t start;
    for (attempt = 0; attempt < 3; attempt++) {
        q_expected_notice = expected_notice;
        if (!q_manage(operation, 0)) {
            q_expected_notice = 0;
            q_error = TASK_ERROR("DMA transmission failed");
            return 0;
        }
        start = tasks_now();
        while ((uint32_t)(tasks_now() - start) < 500) {
            if (!q_expected_notice) return 1;
            tasks_poll();
        }
    }
    q_expected_notice = 0;
    q_error = TASK_ERROR("queue query timed out; check link and v6+ firmware");
    return 0;
}

uint8_t DFQueue_Begin(void)
{
    uint8_t i;
    q_error = TASK_ERROR("none");
    q_last_notice = 0;
    /* 尚有在途任务时不能重新握手丢失其身份。 */
    for (i = 0; i < DF_QUEUE_MAX_TASKS; i++) {
        if (q_slots[i].id && (!q_slots[i].received || q_slots[i].process != 255)) {
            q_error = TASK_ERROR("local tasks still active; wait or cancel first");
            return 0;
        }
    }
    q_enabled = 0;
    if (!q_query(0, 0x21)) return 0;
    if (q_query_id < 6) {
        q_error = TASK_ERROR("device does not support queue v6");
        return 0;
    }
    q_version = q_query_id;
    if (!q_query(7, 0x28)) return 0;
    if (!q_query_id || q_query_process != 16) {
        q_error = TASK_ERROR("device queue is not empty or next task ID is invalid");
        return 0;
    }
    memset(q_slots, 0, sizeof(q_slots));
    q_next = q_query_id;
    q_stop_notice = 0;
    q_enabled = 1;
    return 1;
}

void DFQueue_Cancel(void)
{
    uint8_t zero[12] = {0};
    /* 两个发送都是尽力而为，断线时不能确认车端已停车。
     * 保留最近错误，供调用者打印；取消后下一批必须重新 Begin。
     */
    q_manage(4, 0);
    tasks_write(2,0x62,zero,sizeof(zero));
    q_enabled = 0;
    memset(q_slots, 0, sizeof(q_slots));
}

/* 在调用者上下文处理，避免从解析回调中嵌套发送。 */
static uint8_t q_stopped(void)
{
    if (!q_stop_notice) return 0;
    q_last_notice = q_stop_notice;
    q_error = TASK_ERROR("device stopped the queue");
    DFQueue_Cancel();
    return 1;
}

uint8_t DFQueue_Status(uint16_t id, uint8_t *process, uint8_t *notice)
{
    uint8_t i;
    if (!process || !notice) return 0;
    for (i = 0; i < DF_QUEUE_MAX_TASKS; i++) {
        if (id && q_slots[i].id == id && q_slots[i].received) {
            *process = q_slots[i].process;
            *notice = q_slots[i].notice;
            return 1;
        }
    }
    return 0;
}

static uint8_t q_number(uint8_t *destination, float value)
{
    double scaled = (double)value * 10000.0;
    if (!isfinite(scaled) || scaled >= 2147483648.0 || scaled < (-2147483647.0 - 1.0)) return 0;
    {
        uint32_t bits = (uint32_t)(int32_t)scaled;
        uint8_t i;
        for (i=0;i<4;i++) destination[i]=(uint8_t)(bits>>(i*8));
    }
    return 1;
}

/* 首帧就收到终态和正常 Wait 共用判据，版本取自 02/85 00 的应答。 */
static uint8_t q_terminal_result(uint8_t notice)
{
    if (notice == 0 || (q_version < 8 && notice == 0x27)) return DF_QUEUE_WAIT_DONE;
    if (q_version >= 7 && (notice == 0x24 || notice == 0x26)) return DF_QUEUE_WAIT_WARN;
    if (q_version >= 8 && notice == 0x27) return DF_QUEUE_WAIT_WARN;
    return DF_QUEUE_WAIT_FAULT;
}

static uint16_t q_submit(uint8_t command, const float *values, uint8_t count, uint8_t grade)
{
    uint8_t payload[19];
    uint8_t i;
    uint8_t slot = DF_QUEUE_MAX_TASKS;
    uint8_t length = (uint8_t)(count * 4 + (command == 0x63 ? 0 : 1));
    uint8_t attempt;
    uint8_t process;
    uint8_t notice;
    uint16_t id;
    uint32_t start;
    q_error = TASK_ERROR("none");
    q_last_notice = 0;
    if (!q_enabled) {
        q_error = TASK_ERROR("call DFQueue_Begin successfully before submitting");
        return 0;
    }
    /* A previous ID can fail after admission and before Wait. Never append past it. */
    for (i=0;i<DF_QUEUE_MAX_TASKS;i++) {
        if (q_slots[i].id && q_slots[i].received && q_slots[i].process==255 &&
            q_slots[i].notice!=0x11 && q_terminal_result(q_slots[i].notice)==DF_QUEUE_WAIT_FAULT)
            q_stop_notice=q_slots[i].notice;
    }
    if (q_stopped()) return 0;
    if (grade < DF_ACCEL_VERY_LOW || grade > DF_ACCEL_VERY_HIGH) {
        q_error = TASK_ERROR("acceleration grade must be 16..20");
        return 0;
    }
    for (i = 0; i < DF_QUEUE_MAX_TASKS; i++) {
        if (!q_slots[i].id) { slot = i; break; }
    }
    if (slot == DF_QUEUE_MAX_TASKS) {
        q_error = TASK_ERROR("8 local task slots used; consume completed results with Wait");
        return 0;
    }
    for (i = 0; i < count; i++) {
        if (!q_number(payload + 4*i, values[i])) {
            q_error = TASK_ERROR("motion parameter is nonfinite or outside S32 fixed-point range");
            return 0;
        }
    }
    if (command != 0x63) payload[length - 1] = grade;
    id = q_next;
    payload[length] = (uint8_t)id;
    payload[1 + length] = (uint8_t)(id >> 8);
    /* 先登记 ID 再发送，快速回包也能匹配到任务。 */
    q_slots[slot].received = 0;
    q_slots[slot].id = id;
    for (attempt = 0; attempt < 3; attempt++) {
        if (q_stopped()) return 0;
        if (!tasks_write(2,command,payload,length+2)) {
            q_error = TASK_ERROR("DMA transmission failed");
            DFQueue_Cancel();
            return 0;
        }
        start = tasks_now();
        while ((uint32_t)(tasks_now() - start) < 500) {
            if (q_stopped()) return 0;
            if (DFQueue_Status(id, &process, &notice)) {
                if ((process == 0 && notice == 0x10) ||
                    (process > 0 && process < 255 && notice == 0) ||
                    (process == 254 && notice == 0x25) ||
                    (process == 255 && q_terminal_result(notice) != DF_QUEUE_WAIT_FAULT)) {
                    q_next = id == 65535 ? 1 : (uint16_t)(id + 1);
                    return id;  /* 入队确认或后续状态，不表示动作已结束。 */
                }
                if (notice != 0x11) {
                    q_last_notice = notice;
                    q_error = TASK_ERROR("device rejected submitted task");
                    DFQueue_Cancel();
                    return 0;
                }
            }
            tasks_poll();
        }
        /* ACK丢失或队列满：重发完全相同的ID和字节，不消耗新编号。 */
    }
    q_error = TASK_ERROR("task admission timed out or device queue stayed full");
    DFQueue_Cancel();
    return 0;
}

uint16_t DFQueue_Linear(float x, float y, float speed, float yaw, uint8_t grade)
{
    float values[4];
    if (!(speed > 0)) { q_error = TASK_ERROR("linear speed must be positive"); q_last_notice = 0; return 0; }
    values[0] = x; values[1] = y; values[2] = speed; values[3] = yaw;
    /* 普通直线和带旋转直线都用0x64，yaw非零时才扩展payload。 */
    return q_submit(0x64, values, yaw == 0 ? 3 : 4, grade);
}

uint16_t DFQueue_Rotate(float yaw, float omega)
{
    float values[2];
    if (!(omega > 0)) { q_error = TASK_ERROR("angular speed must be positive"); q_last_notice = 0; return 0; }
    values[0] = yaw; values[1] = omega;
    /* 原地旋转帧不含加速度档位。 */
    return q_submit(0x63, values, 2, DF_ACCEL_MEDIUM);
}

uint16_t DFQueue_Arc(float radius, float yaw, float speed, uint8_t grade)
{
    float values[3];
    if (!(radius > 0) || speed == 0) { q_error = TASK_ERROR("arc radius must be positive and speed nonzero"); q_last_notice = 0; return 0; }
    values[0] = radius; values[1] = yaw; values[2] = speed;
    return q_submit(0x66, values, 3, grade);
}

uint8_t DFQueue_Wait(uint16_t id, uint32_t timeout_ms)
{
    uint32_t start = tasks_now();
    uint32_t last = start;
    uint8_t process;
    uint8_t notice;
    uint8_t i;
    uint8_t found = 0;
    q_error = TASK_ERROR("none");
    q_last_notice = 0;
    for (i = 0; i < DF_QUEUE_MAX_TASKS; i++) if (id && q_slots[i].id == id) found = 1;
    if (!found || !timeout_ms) {
        q_error = TASK_ERROR("unknown task ID or zero wait timeout");
        return DF_QUEUE_WAIT_TIMEOUT;
    }
    while ((uint32_t)(tasks_now() - start) < timeout_ms) {
        if (q_stopped()) return DF_QUEUE_WAIT_FAULT;
        if (DFQueue_Status(id, &process, &notice) && process == 255 && notice != 0x11) {
            uint8_t result = q_terminal_result(notice);
            q_last_notice = notice;
            if (result == DF_QUEUE_WAIT_FAULT) {
                q_error = TASK_ERROR("device reported task failure");
                DFQueue_Cancel();
                return DF_QUEUE_WAIT_FAULT;
            }
            for (i = 0; i < DF_QUEUE_MAX_TASKS; i++) if (q_slots[i].id == id) q_slots[i].id = 0;
            return result;
        }
        /* 已入队任务丢失终止帧时查结果，不重复创建运动。 */
        if ((uint32_t)(tasks_now() - last) >= 500) { q_manage(5, id); last = tasks_now(); }
        tasks_poll();
    }
    q_error = TASK_ERROR("task completion timed out; cancellation attempted");
    DFQueue_Cancel();
    return DF_QUEUE_WAIT_TIMEOUT;
}

DFBdbResult df_bdb;
DFMapOdom df_map;
static uint16_t bdb_id, bdb_query_id;
static uint8_t bdb_cmd, bdb_pages, bdb_features, bdb_flags;
static uint8_t bdb_armed, bdb_terminal, bdb_failed, bdb_recording;

static uint16_t task_u16(const uint8_t *p)
{
    return (uint16_t)p[0] | ((uint16_t)p[1]<<8);
}

static uint32_t task_u32(const uint8_t *p)
{
    return task_u16(p) | ((uint32_t)task_u16(p+2)<<16);
}

uint8_t DFMap_Subscribe(uint8_t mode)
{
    uint8_t data[2] = {mode,1};
    return mode<=2 && tasks_write(4,0x95,data,2);
}

/* Called only after address and checksum validation. Do not send from RX. */
void DFBdb_Receive(uint8_t a,uint8_t b,const uint8_t *p,uint8_t n)
{
    uint8_t i, prefix;
    if (a==0x6c && b==0x95 && n==35 && p[0]==1) {
        df_map.yaw = (int16_t)task_u16(p+1)/10000.f;
        for (i=0;i<3;i++) {
            df_map.body[i] = (int16_t)task_u16(p+3+i*2)/5000.f;
            df_map.world[i] = (int16_t)task_u16(p+9+i*2)/5000.f;
            df_map.xyz[i] = (int32_t)task_u32(p+15+i*4)/1000.f;
        }
        df_map.ms=task_u32(p+27);
        df_map.us=task_u32(p+31);
        df_map.count++;
        return;
    }
    if (a!=0x6f || !bdb_cmd || n<2 || bdb_failed) return;
    if (bdb_cmd==0x81 && b==0x85 && n==4) {
        uint16_t id=task_u16(p+2);
        if (p[1]==0x21 || p[1]==0x28) return;
        if ((!id && p[0]==255 && p[1]) ||
            (id && id!=q_next && p[1]==0x10) ||
            (id==q_next && p[1] && p[1]!=0x10 && p[1]!=0x25 &&
             !(p[0]==255 && q_terminal_result(p[1])!=DF_QUEUE_WAIT_FAULT))) {
            df_bdb.queue_notice=p[1];
            bdb_failed=1;
        }
        return;
    }
    if (b!=bdb_cmd || bdb_terminal) return;
    if (n==2 && p[0]==255 && p[1]) {
        df_bdb.notice=p[1]; bdb_failed=1; return;
    }
    if (b==0x84) {
        if (p[0]!=1) return;
        if ((n==28 || n==5) && task_u16(p+2)==bdb_id) {
            if (n==28 && p[1]==0x80) { bdb_flags=p[4]; bdb_pages|=1; }
            if (n==5 && p[1]==0x85) { bdb_features=p[4]; bdb_pages|=2; }
        } else if ((n==16 || n==17 || n==30 || n==34 || n==38 || n==23)
                   && task_u16(p+1)==bdb_id && p[3]<=7 && p[5]<=100) {
            df_bdb.state=p[3]; df_bdb.stage=p[4]; df_bdb.percent=p[5]; df_bdb.error=p[6];
            df_bdb.yaw_warning |= (p[9]>>3)&1;
            if (p[3]>=3) {
                bdb_terminal=1;
                if (p[3]!=3 || p[6]) bdb_failed=1;
            }
        }
        return;
    }
    prefix=(b==0x80 && n>=26) ? 26 : 2;
    if (n!=prefix && n!=prefix+12) return;
    if (b==0x80 && p[0]==255 && !p[1] && prefix!=26 && bdb_recording) {
        /* A record without geometry cannot be used for a later crossing. */
        bdb_failed=1;
        return;
    }
    if (n==prefix+12) {
        const uint8_t *tail=p+prefix;
        if (tail[0]!=0xb1 || tail[1]!=1 || tail[11]>100) return;
        df_bdb.valid=tail[2]; df_bdb.used=tail[3]; df_bdb.rejected=tail[4];
        df_bdb.missing=tail[5]; df_bdb.latched=tail[6]; df_bdb.flags=tail[7];
        df_bdb.yaw_warning |= tail[9]>>7;
        df_bdb.percent=tail[11];
    }
    df_bdb.process=p[0]; df_bdb.notice=p[1];
    if (p[1]) { bdb_failed=1; return; }
    if (b==0x81 && p[0]==1) bdb_armed=1;
    if (p[0]!=255) return;
    if (prefix==26) {
        for (i=0;i<4;i++) df_bdb.pose[i]=(int32_t)task_u32(p+2+i*4)/10000.f;
        df_bdb.width=task_u16(p+18); df_bdb.span=task_u16(p+24);
    }
    bdb_terminal=1;
}

static void bdb_reset(uint8_t command)
{
    memset(&df_bdb,0,sizeof(df_bdb));
    bdb_cmd=command;
    bdb_pages=bdb_armed=bdb_terminal=bdb_failed=0;
}

static uint8_t bdb_encode(uint8_t *p,const float *values,uint8_t n)
{
    uint8_t i;
    if (!values) return 0;
    for (i=0;i<n;i++) if (!q_number(p+4*i,values[i])) return 0;
    return 1;
}

/* B80/B84 own the chassis. Reject concurrent queue use. */
static uint8_t bdb_run(uint8_t cmd,uint8_t *p,uint8_t n,uint32_t limit)
{
    uint32_t start=tasks_now();
    uint8_t i;
    if (!limit || bdb_cmd) return 0;
    for (i=0;i<DF_QUEUE_MAX_TASKS;i++) if (q_slots[i].id) return 0;
    q_enabled=0;
    bdb_reset(cmd);
    bdb_recording=(cmd==0x80 && n==1);
    if (!tasks_write(2,cmd,p,n)) bdb_failed=1;
    while (!bdb_failed && !bdb_terminal && (uint32_t)(tasks_now()-start)<limit) tasks_poll();
    bdb_cmd=0;
    if (bdb_terminal && !bdb_failed) return 1;
    if (cmd==0x84) { p[1]=2; tasks_write(2,cmd,p,n); }
    DFQueue_Cancel();
    return 0;
}

uint8_t DFBdb_Record(uint32_t limit)
{
    uint8_t type=1;
    return bdb_run(0x80,&type,1,limit);
}

uint8_t DFBdb_Localize(const float pose[4],uint32_t limit)
{
    uint8_t p[18];
    p[16]=p[17]=1;
    return bdb_encode(p,pose,4) && bdb_run(0x80,p,sizeof(p),limit);
}

uint8_t DFBdb_Calibrate(uint16_t id,uint32_t limit)
{
    uint8_t p[5]={1,0,(uint8_t)id,(uint8_t)(id>>8),0};
    if (!id || bdb_cmd) return 0;
    bdb_id=id;
    return bdb_run(0x84,p,sizeof(p),limit);
}

uint8_t DFBdb_Pass(const float pose[4],uint8_t wall,uint16_t span,uint16_t width,
                   const float line[5],uint32_t limit)
{
    uint8_t arm[22], pass[21], probe[5]={1,3,0,0,0};
    uint32_t start, last;
    uint8_t queue_done=0;
    float distance_sq;
    if (!limit || bdb_cmd || wall>1 || span<2500 || span>8000 || width<100 || width>700 ||
        !bdb_encode(arm,pose,4) || !bdb_encode(pass+1,line,5)) return 0;
    distance_sq=line[0]*line[0]+line[1]*line[1];
    if (distance_sq>10000.f || line[2]<.0001f || line[2]>2 || line[3]<0 ||
        line[4]-line[3]<.15f || line[4]-line[3]>1.8f || line[4]*line[4]>distance_sq) return 0;
    if (!DFQueue_Begin()) return 0;
    q_enabled=0; /* no normal appends during or after the pass */
    bdb_reset(0x84);
    if (++bdb_query_id==0) ++bdb_query_id;
    bdb_id=bdb_query_id;
    probe[2]=(uint8_t)bdb_id; probe[3]=(uint8_t)(bdb_id>>8);
    start=tasks_now();
    if (!tasks_write(2,0x84,probe,5)) bdb_failed=1;
    while (!bdb_failed && bdb_pages!=3 && (uint32_t)(tasks_now()-start)<1000) tasks_poll();
    bdb_cmd=0;
    if (bdb_failed || bdb_pages!=3 || (bdb_flags&12)!=4 || (bdb_features&6)!=6) return 0;

    bdb_reset(0x81);
    arm[16]=1; arm[17]=wall;
    arm[18]=(uint8_t)span; arm[19]=(uint8_t)(span>>8);
    arm[20]=(uint8_t)width; arm[21]=(uint8_t)(width>>8);
    start=tasks_now();
    if (!tasks_write(2,0x81,arm,22)) goto failed;
    while (!bdb_failed && !bdb_armed && !bdb_terminal && (uint32_t)(tasks_now()-start)<1000 &&
           (uint32_t)(tasks_now()-start)<limit) tasks_poll();
    if (bdb_failed || !bdb_armed || bdb_terminal || (uint32_t)(tasks_now()-start)>=limit) goto failed;
    q_slots[0].id=q_next;
    q_enabled=1;
    pass[0]=8;
    if (!tasks_write(2,0x85,pass,21)) goto failed;
    last=tasks_now();
    while (!bdb_failed && !q_stop_notice && (uint32_t)(tasks_now()-start)<limit) {
        if (q_slots[0].received && q_slots[0].process==255) {
            df_bdb.queue_notice=q_slots[0].notice;
            if (q_terminal_result(df_bdb.queue_notice)==DF_QUEUE_WAIT_FAULT) break;
            queue_done=1;
        }
        if (queue_done && bdb_terminal) {
            q_slots[0].id=0;
            q_enabled=bdb_cmd=0;
            return 1;
        }
        if (!queue_done && (uint32_t)(tasks_now()-last)>=1000) {
            if (!q_manage(5,q_next)) break;
            last=tasks_now();
        }
        tasks_poll();
    }
failed:
    bdb_cmd=0;
    DFQueue_Cancel();
    return 0;
}
