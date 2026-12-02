#pragma once
#include <stdint.h>
// Future interface only: no GPIO, interrupts, BLE characteristic or PID enabled.
// 预留接口：当前不读取硬件，也不发送编码器数据。
namespace encoder {
struct Sample { int32_t ticks[4]; uint32_t timestamp_us; };
void receive(const Sample &sample);
bool latest(Sample &sample);
// Pack a 20-byte little-endian payload for a future separate BLE characteristic.
void encode(const Sample &sample, uint8_t (&out)[20]);
}
