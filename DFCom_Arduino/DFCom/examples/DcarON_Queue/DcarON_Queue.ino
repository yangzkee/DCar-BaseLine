// Explicit one-lap test. Use only in a clear area with an independent stop.
// Set to 1 before uploading to run once on reset. The default only reads Odom.
#include <DFCom.h>
#ifndef RUN_ONE_LAP
#define RUN_ONE_LAP 0
#endif
volatile uint8_t lastWarning = 0;
volatile uint8_t lapResult = 0;

void setup() {
    DFCom.begin();
    DFCom.subscribeOdom(10);
    if (!RUN_ONE_LAP) return;
    DFCom.serviceDelay(3000);
    if (!DFQueue_Begin()) { lapResult=DF_QUEUE_WAIT_FAULT; return; }
    uint16_t ids[4];
    for (uint8_t i=0;i<4;i++) {
        // SI even if the legacy API uses cm. Wait for admission, not completion.
        ids[i]=(i%2) ? DFQueue_Linear(-0.60f,0,0.15f,0,18)
                     : DFQueue_Arc(0.30f,3.14159265f,-0.15f,18);
        if (!ids[i]) { DFQueue_Cancel(); lapResult=DF_QUEUE_WAIT_FAULT; return; }
    }
    for (uint8_t i=0;i<4;i++) {
        uint8_t result=DFQueue_Wait(ids[i],30000);
        if (result==DF_QUEUE_WAIT_WARN) lastWarning=DFQueue_LastNotice();
        else if (result!=DF_QUEUE_WAIT_DONE) { lapResult=result; return; }
    }
    lapResult=lastWarning ? DF_QUEUE_WAIT_WARN : DF_QUEUE_WAIT_DONE;
}

void loop() { DFCom.update(); }
