#pragma once
#include "protocol.h"
#include <stdint.h>
#include <stdbool.h>

void ble_server_init(void);

void ble_server_poll(void);

// Consume a fresh command and record its receive-to-apply delay.
bool ble_server_get_latest_cmd(CmdPacket *out, uint32_t apply_time_us);

void ble_server_send_ack(uint32_t seq_echo,
                         int16_t  applied_left,
                         int16_t  applied_right,
                         uint8_t  status);

typedef struct {
    uint32_t rx_valid;
    uint32_t rx_drop_crc;
    uint32_t seq_gap_lost;

    uint32_t inter_arrival_avg_us;
    uint32_t inter_arrival_max_us;

    uint32_t rx_to_apply_avg_us;
    uint32_t rx_to_apply_max_us;

    bool     connected;
} BleStats;

// Snapshot and reset interval statistics.
void ble_stats_snapshot(BleStats *out);

uint32_t ble_server_rx_count(void);
uint32_t ble_server_drop_count(void);


bool ble_server_connected();
bool ble_server_take_link_reset();
