#ifndef DF_TASKS_H
#define DF_TASKS_H
#include <stdint.h>
/* Shared queue, SI units on both platforms. Call Begin once per batch.
 * Submit lookahead segments BEFORE waiting for their individual results. */
#define DF_QUEUE_MAX_TASKS    8
#define DF_QUEUE_WAIT_DONE    1  /* 终态0x00；v6/v7的0x27也合格 */
#define DF_QUEUE_WAIT_TIMEOUT 2  /* 超时、未知ID或零时限 */
#define DF_QUEUE_WAIT_FAULT   3  /* 车端故障；LastNotice保留原因码 */
#define DF_QUEUE_WAIT_WARN    4  /* v7+ 0x24/0x26；v8+ 0x27 表示末端位置误差>=5mm */
#define DF_ACCEL_VERY_LOW    16
#define DF_ACCEL_LOW         17
#define DF_ACCEL_MEDIUM      18
#define DF_ACCEL_HIGH        19
#define DF_ACCEL_VERY_HIGH   20
uint8_t DFQueue_Begin(void);
uint16_t DFQueue_Linear(float x_m, float y_m, float speed_mps, float yaw_rad, uint8_t grade);
uint16_t DFQueue_Rotate(float yaw_rad, float omega_rad_s);
uint16_t DFQueue_Arc(float radius_m, float yaw_rad, float signed_speed_mps, uint8_t grade);
uint8_t DFQueue_Wait(uint16_t id, uint32_t timeout_ms);
uint8_t DFQueue_Status(uint16_t id, uint8_t *process, uint8_t *notice);
void DFQueue_Cancel(void);
/* 主循环中的最近一次操作结果；取消保留错误，便于打印。 */
const char *DFQueue_LastError(void);
uint8_t DFQueue_LastNotice(void);
/* 仅由已校验地址、长度和校验和的接收分发器调用。 */
void DFQueue_Receive(const uint8_t *payload, uint8_t len);


/* BDB coordinates use m and rad. span/width use the native 0.1 mm unit.
 * All motion calls block with RX service. One owner per serial port.
 * Call only on a stationary, clear chassis. No implicit retries or Flash saves. */
typedef struct {
    float pose[4];                  /* map x,y,z,yaw */
    uint16_t span, width;
    uint8_t process, notice, percent, yaw_warning;
    uint8_t valid, used, rejected, missing, latched, flags;
    uint8_t state, stage, error;    /* API3 */
    uint8_t queue_notice;
} DFBdbResult;
typedef struct {
    float yaw, body[3], world[3], xyz[3];
    uint32_t ms, us, count;
} DFMapOdom;
extern DFBdbResult df_bdb;
extern DFMapOdom df_map;
uint8_t DFMap_Subscribe(uint8_t mode); /* 0 off, 1 continuous 10 Hz, 2 once */
uint8_t DFBdb_Record(uint32_t timeout_ms);
uint8_t DFBdb_Localize(const float pose[4], uint32_t timeout_ms);
uint8_t DFBdb_Calibrate(uint16_t id, uint32_t timeout_ms); /* API3 RAM trial */
uint8_t DFBdb_Pass(const float pose[4], uint8_t wall, uint16_t span, uint16_t width,
                   const float line[5], uint32_t timeout_ms); /* x,y,speed,entry,stop */
void DFBdb_Receive(uint8_t a,uint8_t b,const uint8_t *p,uint8_t n);
#endif
