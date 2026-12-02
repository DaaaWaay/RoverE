#include "failsafe.h"
#include "config.h"
#include "pico/time.h"
#include <stdio.h>
// All callers run on the poll-based main execution context.
static uint32_t s_last_feed=0;
static FailsafeState s_state=FS_LINK_LOST;
static uint32_t s_trigger_count=0;
void failsafe_init() { s_last_feed=time_us_32(); s_state=FS_LINK_LOST; s_trigger_count=0; }
void failsafe_feed() { s_last_feed=time_us_32(); s_state=FS_CONTROL_ACTIVE; }
void failsafe_disconnect() {
    if (s_state==FS_CONTROL_ACTIVE) ++s_trigger_count;
    s_state=FS_LINK_LOST;
}
FailsafeState failsafe_update() {
    // Unsigned subtraction handles the microsecond counter wrap.
    if (s_state==FS_CONTROL_ACTIVE && time_us_32()-s_last_feed>=FAILSAFE_TIMEOUT_MS*1000u)
        failsafe_disconnect();
    return s_state;
}
FailsafeState failsafe_state() { return s_state; }
uint32_t failsafe_trigger_count() { return s_trigger_count; }
