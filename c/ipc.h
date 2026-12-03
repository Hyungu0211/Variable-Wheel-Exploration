#pragma once
#include "platform.h"
/* All integers are host-native; both participants run on the same Pi.
   bbox uses normalized (left, top, right, bottom) coordinates. */
/* Defect classes. RUST was added last so existing values keep their meaning.
   CRACK and FOREIGN stop the robot once confirmed; DEPOSIT and RUST only slow it. */
enum { CLEAR, CRACK, DEPOSIT, FOREIGN, RUST };
typedef struct {
    uint64_t frame, captured_ms;
    int32_t kind, simulated;
    float confidence, bbox[4];
    uint32_t reserved;
} Detection;
API uint64_t ipc_clock_ms(void);
API int ipc_publish(const Detection *value);
int ipc_start(void);
bool ipc_snapshot(Detection *out);
void ipc_close(void);
