// Game-specific memory layout override for Champions of Norrath (SLUS_205.65).
//
// The game's memInit() immediately requests a guest block of 0x16C36E4 bytes
// (measured: first guest malloc after SetupHeap). With the built-in guest heap
// hard cap 0x01F00000, the heap [0x8EC920, 0x1F00000) offers only 0x16136E0
// bytes, the malloc returns NULL, and boot stalls in memInit's byte-fill.
//
// Heap [0x8EC920, 0x1FC0000): the request ends at 0x8EC920 + 0x16C36E4 =
// 0x1FB0004, leaving a full 60 KiB of headroom under the main stack base.
// This mirrors the real-hardware layout where SetupHeap(_end, -1) yields a
// heap growing up toward the stack base (see progress.md 2026-12-10).
//
// Async callback stack pool [0x80000, 0x100000) (512 KiB = 32 x 16 KiB slots):
// the previous pool [0x1FB1000, 0x1FC0000) held only 3 slots, but the game
// registers IRQ handlers from four distinct (thread, depth) pairs (main 1,
// threads 2 and 3, and the synthetic invocation thread -1); each pair caches
// a slot forever, so the 4th reservation threw "EE invocation stack space
// exhausted" mid-boot. The pool is carved down from asyncTop, and the region
// was measured safe by a SIGSEGV fault guard over [0x7FFF0, 0x100000) during
// a full 60 s pad-script run: exactly one access occurred (a single boot-time
// store to 0x82000, a zero page) - below the arena base, in the range of the
// 32nd (never-carved) slot. The arena's low part [0x8EC920, 0x100000) was
// never touched. Caveat: if the game ever starts using the arena's low part
// during long gameplay, it would land in carved pool slots; watch for it.
// The alternative - running handlers on the $sp saved at registration (as
// real hardware does) - was measured and rejected: that sp aliases the
// preempted thread's live stack (the main thread sits a few dozen bytes
// below the registration sp inside initVIF when the DMAC IRQ fires) and the
// handler clobbers the saved $ra, killing the main thread (progress.md
// 2026-12-13).
//
// Main thread stack (SetupThread: base 0x1FC0000, size 0x40000) occupies
// [0x1FC0000, 0x2000000).
#include "game_overrides.h"
#include "ps2_runtime.h"

namespace
{
    void applyChampionsOfNorrathMemoryLayout(PS2Runtime &runtime)
    {
        constexpr uint32_t kHeapHardLimit = 0x01FC0000u; // heap [0x8EC920, 0x1FC0000)
        constexpr uint32_t kAsyncFloor = 0x00080000u;    // async callback stacks
        constexpr uint32_t kAsyncTop = 0x00100000u;      // below game .text at 0x100000
        runtime.setGuestMemoryLayout(kHeapHardLimit, kAsyncFloor, kAsyncTop);
    }
}

PS2_REGISTER_GAME_OVERRIDE("champions-of-norrath-memory-layout",
                           "SLUS_205.65",
                           0,
                           0,
                           &applyChampionsOfNorrathMemoryLayout)
