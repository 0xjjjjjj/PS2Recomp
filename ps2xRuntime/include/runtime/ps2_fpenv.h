// Host float environment per thread: PS2-style flush to zero, and a denormal trap probe (x86-64)
#pragma once
#include <cstdint>

namespace ps2fpenv
{
    // At thread start: FTZ+DAZ unless HALOGEN_FTZ=0; HALOGEN_DENORM=1 arms the DE/UE trap counter
    void threadStart(const char *name);
    bool ftzOn();
    bool probeOn();
    // Per-thread DE/UE counts since the last call; top > 0 adds the hottest host PCs of the run
    void report(const char *label, int top);
}
