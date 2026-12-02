#include "encoder.h"
namespace encoder {
static Sample saved{};
static bool available=false;
// Call from the main loop only; future IRQ integration needs synchronization.
void receive(const Sample &sample) { saved=sample; available=true; }
bool latest(Sample &sample) { if (!available) return false; sample=saved; return true; }
void encode(const Sample &sample, uint8_t (&out)[20]) {
    for (unsigned i=0;i<5;++i) {
        uint32_t v=i<4 ? static_cast<uint32_t>(sample.ticks[i]) : sample.timestamp_us;
        for (unsigned j=0;j<4;++j) out[i*4+j]=static_cast<uint8_t>(v>>(8*j));
    }
}
}
