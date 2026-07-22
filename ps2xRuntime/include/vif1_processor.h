#pragma once

#include <cstdint>
#include <atomic>

namespace ps2xRuntime {

class VU1Interpreter;

struct VIF1ProcessorState {
    uint32_t cycle_cl = 0;
    uint32_t cycle_wl = 0;
    uint32_t mode = 0;
    uint32_t mask = 0;
    uint32_t row[4] = {0, 0, 0, 0};
    uint32_t col[4] = {0, 0, 0, 0};
    uint32_t base = 0;
    uint32_t ofst = 0;
    uint32_t tops = 0;
    uint32_t itop = 0;
    uint32_t itops = 0;
    uint32_t mark = 0;
    bool double_buffer_toggle = false;
};

class VIF1Processor {
public:
    explicit VIF1Processor(VU1Interpreter *vu1);

    void reset();

    void process(const uint8_t *data, uint32_t bytes);

    VIF1ProcessorState &state() { return m_state; }

    uint64_t vifcodes_seen() const {
        return m_vifcodes_seen.load(std::memory_order_relaxed);
    }
    uint64_t cmd_count(uint8_t cmd) const {
        return m_cmd_hist[cmd & 0x7F].load(std::memory_order_relaxed);
    }
    void dump_cmd_histogram() const;

private:
    VU1Interpreter *m_vu1;
    VIF1ProcessorState m_state;
    std::atomic<uint64_t> m_vifcodes_seen{0};
    std::atomic<uint64_t> m_cmd_hist[128]{};

    uint32_t handle_vifcode(uint32_t vifcode, const uint8_t *payload, uint32_t remaining);
    uint32_t handle_mpg(uint16_t immediate, uint16_t num, const uint8_t *payload, uint32_t remaining);
    uint32_t handle_unpack(uint8_t cmd, uint16_t immediate, uint16_t num, const uint8_t *payload, uint32_t remaining);
    uint32_t handle_direct(uint16_t immediate, const uint8_t *payload, uint32_t remaining, bool hl);
    void handle_mscal(uint16_t immediate);
};

}
