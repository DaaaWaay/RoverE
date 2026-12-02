#include <stdio.h>
#include "pico/stdlib.h"
#include "pico/cyw43_arch.h"
#include "config.h"
#include "protocol.h"
#include "motor_control.h"
#include "failsafe.h"
#include "ble_server.h"
#include <algorithm>
// Ramp to zero before reversing; allow a full control tick at zero duty.
static int16_t slew(int16_t current, int16_t target) {
    if ((current>0 && target<0) || (current<0 && target>0)) target=0;
    return current + std::clamp<int>(target-current, -SLEW_RATE_PER_TICK, SLEW_RATE_PER_TICK);
}
int main() {
    motor_init();
    motor_stop_all();
    stdio_init_all();
    failsafe_init();
    if (cyw43_arch_init()) {
        printf("[INIT] CYW43 failed\n");
        while (true) tight_loop_contents();
    }
    ble_server_init();
    int16_t left=0, right=0;
    uint32_t last_loop=time_us_32(), last_log=0;
    bool armed=false;
    CmdPacket target{};
    while (true) {
        cyw43_arch_poll();
        uint32_t now=time_us_32();
        if (now-last_loop < CONTROL_LOOP_US) continue;
        last_loop=now;
        CmdPacket cmd{};
        bool fresh=ble_server_get_latest_cmd(&cmd, now);
        bool lost=failsafe_update()==FS_LINK_LOST || !ble_server_connected();
        // A disconnect/timeout invalidates the previous motion command.
        // 断连或超时后必须收到新的零油门命令才重新允许运动。
        bool reset = ble_server_take_link_reset();
        if (lost || reset) {
            armed=false; target={}; left=right=0; motor_stop_all();
        }
        if (!lost && fresh) {
            if (!armed && cmd.left==0 && cmd.right==0) armed=true;
            if (armed) target=cmd;
        }
        bool stop=lost || !armed || !(target.flags & CMD_FLAG_ENABLE)
                  || (target.flags & CMD_FLAG_BRAKE) || !MOTOR_WIRING_CONFIRMED;
        if (stop) { left=right=0; motor_stop_all(); }
        else { left=slew(left,target.left); right=slew(right,target.right); motor_set(left,right,false); }
        // Acknowledge each newly consumed command once, not every tick.
        if (fresh && !lost) ble_server_send_ack(cmd.seq,left,right,
            !MOTOR_WIRING_CONFIRMED ? 3 : !armed ? 2 : 0);
        uint32_t ms=to_ms_since_boot(get_absolute_time());
        if (ms-last_log>=1000) {
            last_log=ms;
            BleStats st{}; ble_stats_snapshot(&st);
            printf("[STAT] connected=%d armed=%d wiring=%d L=%d R=%d rx=%lu drop=%lu lost=%lu arr_avg=%luus arr_max=%luus apply_avg=%luus apply_max=%luus fs=%lu\n",
                st.connected,armed,MOTOR_WIRING_CONFIRMED,left,right,
                (unsigned long)st.rx_valid,(unsigned long)st.rx_drop_crc,(unsigned long)st.seq_gap_lost,
                (unsigned long)st.inter_arrival_avg_us,(unsigned long)st.inter_arrival_max_us,
                (unsigned long)st.rx_to_apply_avg_us,(unsigned long)st.rx_to_apply_max_us,
                (unsigned long)failsafe_trigger_count());
        }
    }
}
