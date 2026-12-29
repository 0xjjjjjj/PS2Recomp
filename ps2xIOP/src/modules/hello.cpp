#include "module_factories.h"
#include "ps2x/iop/hello_hook.h"

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>

// Native HELLO.IRX stream driver (SID 0x163a5); protocol per Open-Champions drivers.cpp:193-236,335-356.
namespace ps2x::iop
{
    namespace
    {
        HelloHook g_helloHook = nullptr;
    }

    void setHelloHook(HelloHook hook)
    {
        g_helloHook = hook;
    }
}

namespace ps2x::iop::detail
{
    namespace
    {
        constexpr uint32_t kHelloSid = 0x000163A5u;
        constexpr uint32_t kStreams = 3u;

        class HelloService final : public IopService
        {
        public:
            explicit HelloService(IopHost &host)
                : m_host(host)
            {
            }

            [[nodiscard]] std::string_view name() const override
            {
                return "hello";
            }

            [[nodiscard]] std::span<const uint32_t> sids() const override
            {
                return kSids;
            }

            [[nodiscard]] std::span<const std::string_view> moduleAliases() const override
            {
                return kModuleAliases;
            }

            void reset() override
            {
                m_streams = {};
                m_status = {};
                m_calls.clear();
                m_timerOn = false;
                m_stereo = 1;
            }

            [[nodiscard]] RpcResult handleRpc(const RpcRequest &request) override
            {
                if (request.sid != kHelloSid)
                    return {};

                std::array<uint32_t, 4> w{};
                if (request.send.address != 0u && request.send.size != 0u)
                    (void)m_host.readGuest(request.send.address, w.data(), std::min<size_t>(request.send.size, 16u));
                if (g_helloHook)
                    g_helloHook(request.function, w.data(), m_status.data());
                else
                    command(request.function, w);
                ++m_calls[request.function];
                if (m_log && (++m_total % 4096u) == 0u)
                    dumpStats();

                // Every call answers with the status words, then the first 16 argument bytes.
                std::array<uint8_t, 64> answer{};
                std::memcpy(answer.data(), m_status.data(), sizeof(m_status));
                std::memcpy(answer.data() + 48, w.data(), std::min<size_t>(request.send.size, 16u));
                if (request.receive.address != 0u && request.receive.size != 0u)
                {
                    const size_t n = std::min<size_t>(request.receive.size, answer.size());
                    (void)m_host.writeGuest(request.receive.address, answer.data(), n);
                    if (request.receive.size > n)
                        (void)m_host.zeroGuest(request.receive.address + n, request.receive.size - n);
                }

                RpcResult result;
                result.handled = true;
                result.resultAddress = request.receive.address;
                result.serverDispatchPolicy = ServerDispatchPolicy::Suppress;
                result.signalNowaitCompletion = true;
                result.signalCompletion = true;
                return result;
            }

            void appendDebugMetrics(std::vector<DebugMetric> &metrics) const override
            {
                for (const auto &[fn, n] : m_calls)
                {
                    char label[32];
                    std::snprintf(label, sizeof(label), "fn 0x%x", fn);
                    metrics.push_back({label, n, false});
                }
            }

        private:
            struct Stream
            {
                uint32_t buffer = 0, size = 0, write = 0, read = 0, played = 0, queued = 0;
                int32_t volume = 0, target = 0x3FFF, scale = 0x100;
            };

            void command(uint32_t function, const std::array<uint32_t, 4> &w)
            {
                Stream *st = w[0] < kStreams ? &m_streams[w[0]] : nullptr;
                switch (function & 0xFFF0u)
                {
                case 0x20: // init: all streams silent, timer on
                    m_streams = {};
                    m_timerOn = true;
                    break;
                case 0x30: // stream, ring address in IOP memory, ring size
                    if (st)
                    {
                        *st = {};
                        st->buffer = w[1];
                        st->size = w[2];
                    }
                    break;
                case 0x40: // stream, bytes added, rate, channels | flags
                    if (st && st->size != 0u)
                    {
                        st->write = (st->write + w[1]) % st->size;
                        ++st->queued;
                    }
                    break;
                case 0x50: // status
                    for (uint32_t s = 0; s < kStreams; ++s)
                    {
                        m_status[s * 4u + 0u] = m_streams[s].write;
                        m_status[s * 4u + 1u] = m_streams[s].read;
                        m_status[s * 4u + 2u] = static_cast<uint32_t>(m_streams[s].volume);
                        m_status[s * 4u + 3u] = m_streams[s].played;
                    }
                    break;
                case 0x60: // drop what is buffered
                    if (st && st->size != 0u)
                    {
                        st->write = (st->write + 0x7FFu) & ~0x7FFu;
                        st->read = st->write % st->size;
                        st->played = 0;
                        st->queued = 0;
                    }
                    break;
                case 0x70: // target volume
                    if (st)
                        st->target = static_cast<int32_t>(w[1]);
                    break;
                case 0x80: // stereo on/off, per-stream volume scale
                    m_stereo = w[0];
                    for (uint32_t s = 0; s < kStreams; ++s)
                        m_streams[s].scale = static_cast<int32_t>(w[s + 1u]);
                    break;
                case 0xA0:
                case 0xB0: // timer off around sample uploads
                    m_timerOn = false;
                    break;
                case 0xC0:
                    m_timerOn = true;
                    break;
                default:
                    break;
                }
            }

            void dumpStats() const
            {
                std::fprintf(stderr, "[IOPSTAT-HELLO] calls=%llu\n", static_cast<unsigned long long>(m_total));
                for (const auto &[fn, n] : m_calls)
                    std::fprintf(stderr, "[IOPSTAT-HELLO]  fn=0x%x n=%llu\n", fn, static_cast<unsigned long long>(n));
            }

            inline static constexpr std::array<uint32_t, 1> kSids{kHelloSid};
            inline static constexpr std::array<std::string_view, 1> kModuleAliases{"hello"};

            IopHost &m_host;
            std::array<Stream, kStreams> m_streams{};
            std::array<uint32_t, 12> m_status{};
            std::map<uint32_t, uint64_t> m_calls;
            uint64_t m_total = 0;
            uint32_t m_stereo = 1;
            bool m_timerOn = false;
            bool m_log = std::getenv("HALOGEN_IOPSTAT") != nullptr;
        };
    }

    std::unique_ptr<IopService> createHelloService(IopHost &host)
    {
        return std::make_unique<HelloService>(host);
    }
}
