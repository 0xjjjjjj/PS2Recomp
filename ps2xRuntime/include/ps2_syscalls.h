#ifndef PS2_SYSCALLS_H
#define PS2_SYSCALLS_H

#include "ps2_runtime.h"
#include "ps2_call_list.h"
#include <vector>
#include <mutex>
#include <atomic>
#include <thread>

extern std::atomic<int> g_activeThreads;

static std::mutex g_sys_fd_mutex;

namespace ps2_syscalls
{
#define PS2_DECLARE_SYSCALL(name) void name(uint8_t *rdram, R5900Context *ctx, PS2Runtime *runtime);
    PS2_SYSCALL_LIST(PS2_DECLARE_SYSCALL)
#undef PS2_DECLARE_SYSCALL

    bool dispatchNumericSyscall(uint32_t syscallNumber, uint8_t *rdram, R5900Context *ctx, PS2Runtime *runtime);
    void TODO(uint8_t *rdram, R5900Context *ctx, PS2Runtime *runtime, uint32_t encodedSyscallId);
    void notifyRuntimeStop();
    void dispatchDmacForChannel(uint8_t *rdram, PS2Runtime *runtime, uint32_t channelBase);

    void pollVBlank(uint8_t *rdram, PS2Runtime *runtime);

    void setMainThread();
    bool isMainThread();

    std::mutex& getGuestExecMutex();

    struct WorkerSnapshot { int tid; uint32_t pc; uint32_t ra; };
    std::vector<WorkerSnapshot> snapshotWorkerCtxs();
}

#endif
