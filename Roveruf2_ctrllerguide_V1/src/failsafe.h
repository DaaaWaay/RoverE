#pragma once
#include <stdint.h>
#include <stdbool.h>

typedef enum {
    FS_CONTROL_ACTIVE = 0,
    FS_LINK_LOST      = 1
} FailsafeState;

void     failsafe_init(void);
void     failsafe_feed(void);
FailsafeState failsafe_update(void);
FailsafeState failsafe_state(void);
uint32_t failsafe_trigger_count(void);
void failsafe_disconnect();
