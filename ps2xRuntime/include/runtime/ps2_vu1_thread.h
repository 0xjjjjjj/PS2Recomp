#pragma once
// HALOGEN_VU1_THREAD=1: VIF1 and GIF kicks (all GS input) run in order on a worker thread
#include <atomic>
#include <cstdint>
#include <vector>

namespace vu1thread
{
    enum Stat : int
    {
        PostVif1, PostGif, PostNormal, // kicks posted; normal-mode kicks (source snapshot)
        SyncGsPrivRead, SyncGsPrivWrite, SyncVu1Mem, SyncVif1Reg, SyncVif1Fifo, SyncGifStat,
        SyncStub, SyncFrameEnd, SyncVblank, SyncMesh, SyncSlots, SyncGsEntry, SyncHost, SyncOther,
        SyncWaited, // syncs that found the worker busy
        Signal0, Signal1, Signal2, Signal3, Finish0, Finish1, Finish2, Finish3, Label0, Label1, Label2,
        Label3, FinishIrq, FinishLate, // FINISH interrupts; ones the EE did not predict at the kick
        MskPath3, Path3Deferred, Inline, // MSKPATH3 codes, PATH3 packets held by it, kicks run inline
        PostCsr, GsDisplayWrite, // CSR writes posted in order, display register writes (no wait)
        MeshRace, // engine draw: a mesh rebuilt or its slot reused while the VU1 thread emitted it (0)
        kStats
    };
    extern std::atomic<uint64_t> g_stat[kStats];
    extern std::atomic<uint64_t> g_waitNs; // EE time spent waiting in sync
    extern std::atomic<uint64_t> g_waitBy[kStats], g_waitNsBy[kStats]; // waits by sync reason
    extern bool g_statsOn;                 // HALOGEN_VU1_THREAD_STATS=1 (or the thread on)
    inline void count(Stat s)
    {
        if (g_statsOn)
            g_stat[s].fetch_add(1, std::memory_order_relaxed);
    }
    void report(int frame); // EE thread: a stats line every 600 frames

    struct Item
    {
        std::vector<std::vector<uint8_t>> gif, vif1; // PATH3 then VIF1 transfers, in kick order
        uint32_t mxcsr = 0;
        uint16_t fpucw = 0;
        uint32_t fbrst = 0; // the EE's VU0 FBRST at the kick (VU1 D/T bit enables)
        uint32_t privAddr = 0; // a GS CSR SIGNAL/FINISH clear (privValue bits), after earlier kicks
        uint8_t privWidth = 0; // 0: none
        uint64_t privValue = 0;
    };
    using RunFn = void (*)(void *user, Item &item);

    bool enabled();  // the worker runs
    bool onWorker(); // the calling thread is the worker
    void start(RunFn fn, void *user);
    void post(Item &&item); // EE thread
    extern std::atomic<uint64_t> g_posted, g_done;
    inline bool idle() { return g_done.load(std::memory_order_acquire) == g_posted.load(std::memory_order_relaxed); }
    void waitDrained(bool deliver = true, Stat why = SyncOther); // until the worker ran all posted
    inline void sync(Stat why)
    {
        count(why);
        if (!idle())
            waitDrained(true, why);
    }
    // GS FINISH interrupts stay on the EE: predicted from the posted bytes and raised at the kick
    using IrqFn = void (*)(void *user, uint32_t cause);
    void setGsIrq(IrqFn fn, void *user);
    uint32_t scanFinish(const uint8_t *gif, size_t n, uint32_t *signals = nullptr); // A+D FINISH (SIGNAL)
    // FINISH writes in the DIRECT payloads of a VIF1 stream; cycle and pendImg carry its state
    uint32_t vif1PredictFinish(const uint8_t *data, uint32_t size, uint32_t &cycle, uint32_t &pendImg,
                               uint32_t *signals);
    void predictFinish(uint32_t n);                   // EE: raise n FINISH interrupts now
    void workerFinish();                              // worker: a FINISH that would interrupt
    void deliverLate();                               // EE: interrupts the EE did not predict
    using FbrstFn = uint32_t (*)(void *user);
    void setFbrst(FbrstFn fn, void *user);
    uint32_t itemFbrst(); // worker: FBRST of the item being run
    inline void syncAnyThread(Stat why) // GS entries that other threads use too: no IRQ delivery
    {
        if (!idle() && !onWorker())
        {
            count(why);
            waitDrained(false, why);
        }
    }
    void recycle(Item &item); // any thread: spare buffers for the next posts
    std::vector<uint8_t> takeBuf();
    Item takeItem();
}
