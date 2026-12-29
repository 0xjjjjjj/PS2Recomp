#pragma once

#include <cstdint>

namespace ps2x::iop
{
    // Host replacement for the HELLO stream driver's commands (SID 0x163a5); fills the 12 status words.
    using HelloHook = void (*)(uint32_t function, const uint32_t args[4], uint32_t status[12]);
    void setHelloHook(HelloHook hook);
}
