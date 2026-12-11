// Game-specific memory layout override for Champions of Norrath (SLUS_205.65).
//
// The game's memInit() immediately requests a guest block of 0x16C36E4 bytes
// (measured: first guest malloc after SetupHeap). With the built-in guest heap
// hard cap 0x01F00000, the heap [0x8EC920, 0x1F00000) offers only 0x16136E0
// bytes, the malloc returns NULL, and boot stalls in memInit's byte-fill.
//
// Raising the cap to 0x1FB1000 gives 0x16C46E0 usable bytes; the request ends
// at 0x8EC920 + 0x16C36E4 = 0x1FB0004, leaving 0xFFC of headroom. The async
// callback stack pool is pinned to [0x1FB1000, 0x1FC0000), and the game's
// main thread stack (SetupThread: base 0x1FC0000, size 0x40000) occupies
// [0x1FC0000, 0x2000000) - all three regions pairwise disjoint. This mirrors
// the real-hardware layout where SetupHeap(_end, -1) yields a heap growing up
// toward the stack base (see docs/ps2recomp-upgrade/progress.md 2026-12-10).
#include "game_overrides.h"
#include "ps2_runtime.h"

namespace
{
    void applyChampionsOfNorrathMemoryLayout(PS2Runtime &runtime)
    {
        constexpr uint32_t kHeapHardLimit = 0x01FB1000u; // heap [0x8EC920, 0x1FB1000)
        constexpr uint32_t kAsyncFloor = 0x01FB1000u;    // async callback stacks
        constexpr uint32_t kAsyncTop = 0x01FC0000u;      // main stack base
        runtime.setGuestMemoryLayout(kHeapHardLimit, kAsyncFloor, kAsyncTop);
    }
}

PS2_REGISTER_GAME_OVERRIDE("champions-of-norrath-memory-layout",
                           "SLUS_205.65",
                           0,
                           0,
                           &applyChampionsOfNorrathMemoryLayout)
