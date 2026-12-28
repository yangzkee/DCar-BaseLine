#include "DFCom.h"
#include <cassert>
#include <cstdio>

HardwareSerial Serial;
static uint32_t ticks;
uint32_t millis() { return ticks++; }
void delay(unsigned long n) { ticks+=n; }

struct Device : HardwareSerial {
    unsigned stops=0, admissions=0, armed=0, passes=0, probe=0;
    uint8_t features=6;
    bool marker=true, queue=true, first=false, allow_arm=true;

    void reply(uint8_t b, std::vector<uint8_t> p, uint8_t a=0x6f) {
        std::vector<uint8_t> f={0xdf,151,1,a,b,(uint8_t)p.size()};
        f.insert(f.end(),p.begin(),p.end());
        f.push_back(0xfd);
        uint16_t sum=0;
        for(auto v:f) sum+=v;
        f.push_back(sum&255); f.push_back(sum>>8);
        testRx.insert(testRx.end(),f.begin(),f.end());
    }
    size_t write(const uint8_t *f,size_t n) override {
        assert(n==(size_t)f[5]+9 && f[n-3]==0xfd);
        uint16_t sum=0;
        for(size_t i=0;i<n-2;i++) sum+=f[i];
        assert(sum==f[n-2]+256*f[n-1]);
        auto p=f+6;
        if(f[4]==0x62) ++stops;
        if(f[4]==0x95) {
            assert(f[3]==4 && p[0]==2);
            std::vector<uint8_t> m(35); m[0]=1; m[15]=0xe8; m[16]=3; m[27]=40;
            reply(0x95,m,0x6c);
        }
        if(f[4]==0x85) {
            if(p[0]==0) reply(0x85,{16,0x21,8,0});
            if(p[0]==7) reply(0x85,{16,0x28,42,0});
            if(p[0]==8) {
                assert(f[5]==21 && p[1]==0x10 && p[2]==0x27);
                passes++;
                reply(0x85,{0,0x10,42,0});
                if(marker && first) reply(0x81,{255,0});
                if(queue) reply(0x85,{255,0x26,42,0});
                if(marker && !first) reply(0x81,{255,0});
            }
        }
        if(f[4]==0x64 || f[4]==0x66) {
            assert(f[5]==15 && p[12]==18 && p[13]==42+admissions && !p[14]);
            ++admissions;
            reply(0x85,{0,0x10,p[13],0});
        }
        if(f[4]==0x80) {
            assert((f[5]==1 && *p==1) || (f[5]==18 && p[16]==1 && p[17]==1));
            std::vector<uint8_t> m(38);
            m[0]=255; m[2]=0x10; m[3]=0x27; m[18]=200; m[24]=0xd8; m[25]=14;
            m[26]=0xb1; m[27]=1; m[35]=128; m[37]=100;
            reply(0x80,m);
        }
        if(f[4]==0x84 && p[1]==3) {
            probe++;
            std::vector<uint8_t> m(28);
            m[0]=1; m[1]=0x80; m[2]=p[2]; m[3]=p[3]; m[4]=7;
            reply(0x84,{1,0x85,p[2],p[3],features});
            reply(0x84,m);
        }
        if(f[4]==0x84 && p[1]==0) {
            assert(!p[4]);
            std::vector<uint8_t> m(17);
            m[0]=1; m[1]=p[2]; m[2]=p[3]; m[3]=3; m[5]=100; m[9]=8;
            reply(0x84,m);
        }
        if(f[4]==0x81) {
            assert(f[5]==22 && p[16]==1 && p[18]==0xd8 && p[19]==14 && p[20]==200);
            ++armed;
            if(allow_arm) reply(0x81,{1,0});
        }
        return n;
    }
};

int main() {
    Device port;
    DFCom.begin(115200,port);
    const unsigned stopped=port.stops;
    assert(DFQueue_Begin());
    assert(DFQueue_Arc(.3f,3.14f,-.15f,18)==42);
    assert(DFQueue_Linear(-.6f,0,.15f,0,18)==43);
    assert(port.admissions==2);
    port.reply(0x85,{255,0x27,42,0});
    port.reply(0x85,{255,0,43,0});
    assert(DFQueue_Wait(42,100)==DF_QUEUE_WAIT_WARN && DFQueue_LastNotice()==0x27);
    assert(DFQueue_Wait(43,100)==DF_QUEUE_WAIT_DONE && port.stops==stopped);
    assert(DFMap_Subscribe(2)); DFCom.update();
    assert(df_map.count==1 && df_map.ms==40 && df_map.xyz[0]==1 && DFCom.odom.frameCount==0);
    float pose[4]={1,0,0,0}, line[5]={1,0,.2f,.1f,.7f};
    assert(DFBdb_Record(200) && df_bdb.pose[0]==1 && df_bdb.span==3800 && df_bdb.yaw_warning);
    assert(DFBdb_Localize(pose,200) && df_bdb.width==200);
    assert(DFBdb_Calibrate(1234,200) && df_bdb.state==3 && df_bdb.yaw_warning);
    assert(!DFBdb_Pass(pose,0,20,200,line,200) && !port.probe);
    float outside[5]={.3f,.4f,.2f,.1f,.51f};
    assert(!DFBdb_Pass(pose,0,3800,200,outside,200) && !port.probe);
    port.features=2;
    assert(!DFBdb_Pass(pose,0,3800,200,line,200) && !port.armed && !port.passes);
    port.features=6;
    assert(DFBdb_Pass(pose,0,3800,200,line,200) && df_bdb.queue_notice==0x26);
    port.first=true;
    assert(DFBdb_Pass(pose,1,3800,200,line,200) && port.passes==2 && port.stops==stopped);
    port.allow_arm=false;
    assert(!DFBdb_Pass(pose,0,3800,200,line,200) && port.passes==2);
    port.allow_arm=true; port.marker=false;
    assert(!DFBdb_Pass(pose,0,3800,200,line,200) && port.passes==3);
    port.marker=true; port.queue=false;
    assert(!DFBdb_Pass(pose,0,3800,200,line,200) && port.passes==4);
    assert(port.stops==stopped+3);
    puts("Shared queue, BDB, separated odometry and missing replies passed");
}
