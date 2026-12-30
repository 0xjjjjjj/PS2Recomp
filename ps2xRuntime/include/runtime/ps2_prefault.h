// Code page residency: process fault counters and a one-time touch of the exe's code pages
#pragma once
#include <cstdint>

namespace ps2prefault
{
    // Process page faults so far (Windows PageFaultCount, Linux minflt+majflt; *major: majflt)
    uint64_t pageFaults(uint64_t *major = nullptr);
    // HALOGEN_PREFAULT=1: read one byte per 4 KB page of the main module's executable sections
    void runIfEnabled();
    // FPLOG token bignew: operator new calls >= 256 KB since the last call; top > 0 adds call sites
    void reportBigNew(const char *label, int top);
}
