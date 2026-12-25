#include "iop_cdvd.h"

#include "../core/iop_cpu.h"
#include "../core/iop_kernel.h"
#include "../core/iop_memory.h"
#include "ps2x/iop/iop_host.h"
#include "ps2x/iop/ps2_path.h"
#include "ps2x/iop/virtual_disc.h"

#include <algorithm>
#include <cstdlib>
#include <ctime>
#include <array>
#include <cstring>
#include <filesystem>
#include <limits>
#include <string>
#include <system_error>
#include <utility>
#include <vector>

namespace ps2x::iop::detail
{
    namespace
    {
        constexpr uint32_t kSectorSize = virtual_disc::kSectorSize;
        constexpr uint32_t kCdvdErrorNone = 0u;
        constexpr uint32_t kCdvdErrorRead = 0x30u;
        constexpr uint32_t kCdvdTypePs2Dvd = 0x14u;
        constexpr uint32_t kCdvdReadyComplete = 2u;
        constexpr uint32_t kCdvdStatusPause = 0x0Au;
        constexpr uint32_t kCdvdInitExit = 5u;
        constexpr uint32_t kCdvdCallbackRead = 1u;
        constexpr uint32_t kCdvdCallbackSeek = 4u;
        constexpr uint32_t kCdvdInterruptReadyBits = 0x29u;
        constexpr uint32_t kEventFlagMulti = 2u;
        constexpr uint32_t kCdvdStreamTimeout = 5000u;
        constexpr uint32_t kCdvdSyncTimeout = 15000u;
        constexpr uint32_t kCdvdmanVersion = 0x0226u;
    }

    class IopCdvd::Impl
    {
        public:
            struct Callback
            {
                uint32_t address = 0u;
                uint32_t gp = 0u;
            };

            Impl(IopHost &hostRef, IopMemory &memoryRef, IopKernel &kernelRef)
                : host(hostRef), memory(memoryRef), kernel(kernelRef)
            {
            }

            ~Impl()
            {
                closeFiles();
            }

            void reset()
            {
                closeFiles();
                callback = {};
                initialized = false;
                mediaMode = 0u;
                currentLsn = 0u;
                lastError = kCdvdErrorNone;
                streamFlag = 0u;
                lastReadTimeout = 0u;
                interruptEventFlagId = 0;
                disc.reset();
                completionCallback.reset();
                imageHandle = 0u;
            }

            bool dispatchImport(uint16_t ordinal, IopCpuState &cpu)
            {
                const uint32_t a0 = cpu.gpr[4];
                const uint32_t a1 = cpu.gpr[5];
                const uint32_t a2 = cpu.gpr[6];

                switch (ordinal)
                {
                case 4: // sceCdInit
                    initialized = a0 != kCdvdInitExit;
                    if (initialized)
                    {
                        callback = {};
                        completionCallback.reset();
                    }
                    lastError = kCdvdErrorNone;
                    cpu.gpr[2] = 1u;
                    return true;

                case 5: // sceCdStandby
                    cpu.gpr[2] = 1u;
                    return true;

                case 6: // sceCdRead
                {
                    const bool okRead = readSectors(a0, a1, a2);
                    if (okRead)
                    {
                        signalCommandComplete();
                        if (callback.address != 0u)
                        {
                            completionCallback = CompletionCallback{
                                callback.address,
                                callback.gp,
                                kCdvdCallbackRead,
                            };
                        }
                        cpu.gpr[2] = 1u;
                    }
                    else
                        cpu.gpr[2] = 0u;
                    return true;
                }

                case 7: // sceCdSeek
                    currentLsn = a0;
                    lastError = kCdvdErrorNone;
                    signalCommandComplete();
                    if (callback.address != 0u)
                    {
                        completionCallback = CompletionCallback{
                            callback.address,
                            callback.gp,
                            kCdvdCallbackSeek,
                        };
                    }
                    cpu.gpr[2] = 1u;
                    return true;

                case 8: // sceCdGetError
                    cpu.gpr[2] = lastError;
                    return true;

                case 10: // sceCdSearchFile
                    cpu.gpr[2] = searchFile(a0, a1) ? 1u : 0u;
                    return true;

                case 11: // sceCdSync
                    cpu.gpr[2] = 0u;
                    return true;

                case 12: // sceCdGetDiskType
                    cpu.gpr[2] = kCdvdTypePs2Dvd;
                    return true;

                case 13: // sceCdDiskReady
                    cpu.gpr[2] = kCdvdReadyComplete;
                    return true;

                case 24: // sceCdReadClock
                    cpu.gpr[2] = readClock(a0) ? 1u : 0u;
                    return true;

                case 28: // sceCdStatus
                    cpu.gpr[2] = kCdvdStatusPause;
                    return true;

                case 37: // sceCdCallback
                {
                    const uint32_t previous = callback.address;
                    callback = {a0, cpu.gpr[28]};
                    cpu.gpr[2] = previous;
                    return true;
                }

                case 50: // sceCdSC
                {
                    const int32_t code = static_cast<int32_t>(a0);
                    switch (code)
                    {
                    case -23: // Translate a logical sector for a dual-layer disc.
                        // The host image exposes one continuous LSN space, so no layer offset is required.
                        cpu.gpr[2] = a1 != 0u ? memory.read32(a1) : 0u;
                        return true;
                    case -18:
                        lastReadTimeout = a1 != 0u ? memory.read32(a1) : 0u;
                        cpu.gpr[2] = 0u;
                        return true;
                    case -17:
                        cpu.gpr[2] = kCdvdStreamTimeout;
                        return true;
                    case -15:
                        cpu.gpr[2] = kCdvdSyncTimeout;
                        return true;
                    case -11:
                        cpu.gpr[2] = static_cast<uint32_t>(ensureInterruptEventFlag());
                        return true;
                    case -9:
                        cpu.gpr[2] = kCdvdmanVersion;
                        return true;
                    case -2:
                        lastError = a1 != 0u ? memory.read8(a1) : kCdvdErrorNone;
                        cpu.gpr[2] = lastError;
                        return true;
                    case -1:
                    case 0:
                    case 1:
                    case 2:
                        if (a1 != 0u)
                            memory.write32(a1, lastError & 0xFFu);
                        if (code != -1)
                            streamFlag = static_cast<uint32_t>(code);
                        cpu.gpr[2] = streamFlag;
                        return true;
                    default:
                        // sceCdSC is intentionally extensible; unsupported controls are no-ops in cdvdman.
                        cpu.gpr[2] = 0u;
                        return true;
                    }
                }

                case 75: // sceCdMmode
                    mediaMode = a0;
                    cpu.gpr[2] = 1u;
                    return true;

                default:
                    return false;
                }
            }

            std::optional<CompletionCallback> takeCompletionCallback() noexcept
            {
                std::optional<CompletionCallback> result = completionCallback;
                completionCallback.reset();
                return result;
            }

        private:
            // sceCdCLOCK: status, then BCD second, minute, hour, a pad byte, day, month and two-digit year. Memory
            // card drivers stamp saved files with it, so an unanswered call leaves garbage dates on the card.
            bool readClock(uint32_t address)
            {
                const std::time_t now = std::time(nullptr);
                std::tm local{};
#ifdef _WIN32
                localtime_s(&local, &now);
#else
                localtime_r(&now, &local);
#endif
                if (std::getenv("HALOGEN_DET") != nullptr)
                {
                    // det mode: same fixed RTC as the EE sceCdReadClock stub (2004-03-01 12:00:00).
                    local = std::tm{};
                    local.tm_year = 104;
                    local.tm_mon = 2;
                    local.tm_mday = 1;
                    local.tm_hour = 12;
                }
                const auto bcd = [](int value)
                { return static_cast<uint8_t>(((value / 10) << 4) | (value % 10)); };
                const uint8_t clock[8] = {
                    0u,
                    bcd(local.tm_sec),
                    bcd(local.tm_min),
                    bcd(local.tm_hour),
                    0u,
                    bcd(local.tm_mday),
                    bcd(local.tm_mon + 1),
                    bcd((local.tm_year + 1900) % 100),
                };
                return address != 0u && memory.writeRam(address, clock, sizeof(clock));
            }

            int ensureInterruptEventFlag()
            {
                if (interruptEventFlagId == 0)
                {
                    interruptEventFlagId = kernel.createInternalEventFlag(
                        kEventFlagMulti, 0u, kCdvdInterruptReadyBits);
                }
                return interruptEventFlagId;
            }

            void signalCommandComplete()
            {
                if (interruptEventFlagId != 0)
                    (void)kernel.setInternalEventFlag(interruptEventFlagId, kCdvdInterruptReadyBits);
            }

            std::filesystem::path hostCdRoot() const
            {
                return std::filesystem::path(host.hostPath(HostPathKind::CdRoot));
            }

            void closeFiles()
            {
                if (imageHandle != 0u)
                    host.closeHostFile(imageHandle);
                imageHandle = 0u;
            }

            bool searchFile(uint32_t resultAddress, uint32_t nameAddress)
            {
                if (resultAddress == 0u || nameAddress == 0u)
                    return false;

                const std::string guestPath = memory.readString(nameAddress, 1024u);
                if (!disc.ensureBuilt(hostCdRoot()))
                    return false;

                CdDiscLookup lookup{};
                if (!disc.search(guestPath, lookup))
                    return false;

                // sceCdlFILE: lsn, size, name[16], date/flags[8].
                std::array<uint8_t, 32u> result{};
                virtual_disc::writeLe32(result.data(), lookup.lsn);
                virtual_disc::writeLe32(result.data() + 4u, lookup.size);
                std::memcpy(result.data() + 8u, lookup.name.data(), std::min<size_t>(16u, lookup.name.size()));
                result[24u] = lookup.directory ? 2u : 0u;
                return memory.writeRam(resultAddress, result.data(), result.size());
            }

            bool readSectors(uint32_t lsn, uint32_t sectors, uint32_t destination)
            {
                if (sectors == 0u)
                {
                    lastError = kCdvdErrorNone;
                    return true;
                }
                const uint64_t byteCount64 = static_cast<uint64_t>(sectors) * kSectorSize;
                if (byteCount64 > IopMemory::RamSize || !memory.ownsRamRange(destination, static_cast<size_t>(byteCount64)))
                {
                    lastError = kCdvdErrorRead;
                    return false;
                }
                const size_t byteCount = static_cast<size_t>(byteCount64);
                std::vector<uint8_t> bytes(byteCount, 0u);

                bool read = false;
                const std::string imagePath = host.hostPath(HostPathKind::CdImage);
                if (!imagePath.empty())
                {
                    if (imageHandle == 0u)
                        imageHandle = host.openHostFile(imagePath);
                    if (imageHandle != 0u)
                    {
                        size_t bytesRead = 0u;
                        read = host.readHostFile(imageHandle,
                                                 static_cast<uint64_t>(lsn) * kSectorSize,
                                                 bytes.data(),
                                                 byteCount,
                                                 bytesRead) &&
                               bytesRead == byteCount;
                    }
                }

                if (!read && disc.ensureBuilt(hostCdRoot()))
                {
                    read = true;
                    for (uint32_t sector = 0u; sector < sectors; ++sector)
                    {
                        if (!disc.readSector(lsn + sector, bytes.data() + static_cast<size_t>(sector) * kSectorSize))
                        {
                            read = false;
                            break;
                        }
                    }
                }

                if (!read || !memory.writeRam(destination, bytes.data(), bytes.size()))
                {
                    lastError = kCdvdErrorRead;
                    return false;
                }
                lastError = kCdvdErrorNone;
                return true;
            }

            IopHost &host;
            IopMemory &memory;
            IopKernel &kernel;
            VirtualDisc disc;
            Callback callback;
            std::optional<CompletionCallback> completionCallback;
            bool initialized = false;
            uint32_t mediaMode = 0u;
            uint32_t currentLsn = 0u;
            uint32_t lastError = kCdvdErrorNone;
            uint32_t streamFlag = 0u;
            uint32_t lastReadTimeout = 0u;
            int interruptEventFlagId = 0;
            uint64_t imageHandle = 0u;
        };

    IopCdvd::IopCdvd(IopHost &host, IopMemory &memory, IopKernel &kernel)
        : m_impl(std::make_unique<Impl>(host, memory, kernel))
    {
    }

    IopCdvd::~IopCdvd() = default;

    void IopCdvd::reset() noexcept
    {
        m_impl->reset();
    }

    bool IopCdvd::dispatchImport(uint16_t ordinal, IopCpuState &cpu)
    {
        return m_impl->dispatchImport(ordinal, cpu);
    }

    std::optional<IopCdvd::CompletionCallback> IopCdvd::takeCompletionCallback() noexcept
    {
        return m_impl->takeCompletionCallback();
    }
}
