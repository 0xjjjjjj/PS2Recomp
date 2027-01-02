#include "runtime/gs/ps2_gif_arbiter.h"
#include "runtime/ps2_vu1_thread.h"
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>

extern int g_vifLogFrame;
extern int g_gsGifPath; // gs_frontend.cpp: the path of the packet the GS is processing
namespace
{ // [tmp] HALOGEN_GIFLOG=file (HALOGEN_GIFLOG_FROM=frame): one line per packet the GS processes
    FILE *gifLog()
    {
        static FILE *f = std::getenv("HALOGEN_GIFLOG") ? std::fopen(std::getenv("HALOGEN_GIFLOG"), "w") : nullptr;
        return f;
    }
    const int gifLogFrom = std::getenv("HALOGEN_GIFLOG_FROM") ? std::atoi(std::getenv("HALOGEN_GIFLOG_FROM")) : 0;
    unsigned long long gifLogSeq = 0;
    void gifLogPacket(int path, const uint8_t *d, uint32_t n)
    {
        FILE *f = gifLog();
        if (!f || g_vifLogFrame < gifLogFrom) return;
        uint64_t h = 0xcbf29ce484222325ull;
        for (uint32_t i = 0; i < n; ++i) h = (h ^ d[i]) * 0x100000001b3ull;
        std::fprintf(f, "%d %llu p%d %u %016llx\n", g_vifLogFrame, gifLogSeq++, path, n,
                     static_cast<unsigned long long>(h));
    }
}

GifArbiter::GifArbiter(ProcessPacketFn processFn)
    : m_processFn(std::move(processFn))
{
}

bool GifArbiter::isImagePacket(const uint8_t *data, uint32_t sizeBytes)
{
    if (!data || sizeBytes < 16u)
        return false;

    uint64_t tagLo = 0;
    std::memcpy(&tagLo, data, sizeof(tagLo));
    const uint8_t flg = static_cast<uint8_t>((tagLo >> 58) & 0x3u);
    // FLG=3 ("disabled" in the GS manual) behaves exactly like IMAGE: NLOOP qwords of image data.
    return flg == 2u || flg == 3u;
}

namespace
{
std::vector<std::vector<uint8_t>> t_spare; // reused packet buffers (EE thread; no mingw emulated TLS)
}

void GifArbiter::submit(GifPathId pathId, const uint8_t *data, uint32_t sizeBytes, bool path2DirectHl)
{
    vu1thread::syncAnyThread(vu1thread::SyncGsEntry);
    if (!data || sizeBytes < 16 || !m_processFn)
        return;

    GifArbiterPacket pkt;
    pkt.pathId = pathId;
    pkt.path2DirectHl = (pathId == GifPathId::Path2) && path2DirectHl;
    pkt.path3Image = (pathId == GifPathId::Path3) && isImagePacket(data, sizeBytes);
    if (!t_spare.empty())
    {
        pkt.data = std::move(t_spare.back());
        t_spare.pop_back();
    }
    pkt.data.assign(data, data + sizeBytes); // one copy: resize would zero-fill the grown part first
    m_queue.push_back(std::move(pkt));
}

void GifArbiter::submitOwned(GifPathId pathId, std::vector<uint8_t> &buf)
{
    vu1thread::syncAnyThread(vu1thread::SyncGsEntry);
    if (buf.size() < 16 || !m_processFn)
        return;

    GifArbiterPacket pkt;
    pkt.pathId = pathId;
    pkt.path3Image = (pathId == GifPathId::Path3) && isImagePacket(buf.data(), static_cast<uint32_t>(buf.size()));
    pkt.data.swap(buf);
    if (!t_spare.empty())
    {
        buf.swap(t_spare.back());
        t_spare.pop_back();
    }
    buf.clear();
    m_queue.push_back(std::move(pkt));
}

void HalogenGifLogMark(unsigned long long tick) // [tmp] vblank marker in the packet log (det park)
{
    if (FILE *f = gifLog())
        std::fprintf(f, "V %llu f=%d\n", tick, g_vifLogFrame);
}

void GifArbiter::drain()
{
    vu1thread::syncAnyThread(vu1thread::SyncGsEntry);
    if (!m_processFn)
        return;

    std::stable_sort(m_queue.begin(), m_queue.end(),
                     [](const GifArbiterPacket &a, const GifArbiterPacket &b)
                     {
                         // DIRECTHL cannot preempt PATH3 IMAGE transfers.
                         if (a.path2DirectHl != b.path2DirectHl || a.path3Image != b.path3Image)
                         {
                             if (a.path3Image && b.path2DirectHl)
                                 return true;
                             if (a.path2DirectHl && b.path3Image)
                                 return false;
                         }
                         return pathPriority(a.pathId) < pathPriority(b.pathId);
                     });

    for (size_t i = 0; i < m_queue.size(); ++i)
    {
        auto &pkt = m_queue[i];
        if (!pkt.data.empty())
        {
            gifLogPacket(static_cast<int>(pkt.pathId), pkt.data.data(), static_cast<uint32_t>(pkt.data.size()));
            g_gsGifPath = static_cast<int>(pkt.pathId);
            m_processFn(pkt.data.data(), static_cast<uint32_t>(pkt.data.size()));
        }
    }
    for (auto &pkt : m_queue)
        if (t_spare.size() < 64 && pkt.data.capacity() && pkt.data.capacity() <= (1u << 20))
            t_spare.push_back(std::move(pkt.data));
    m_queue.clear();
}

void GifArbiter::submitAndDrain(GifPathId pathId, const uint8_t *data, uint32_t sizeBytes, bool path2DirectHl)
{
    vu1thread::syncAnyThread(vu1thread::SyncGsEntry);
    static bool busy = false; // a packet is being processed: nested submits take the queue
    if (busy || !m_queue.empty() || !data || sizeBytes < 16 || !m_processFn)
    {
        submit(pathId, data, sizeBytes, path2DirectHl);
        drain();
        return;
    }
    // One packet: drain's sort is a no-op, so process it in place (the copy was ~3% of the EE)
    busy = true;
    gifLogPacket(static_cast<int>(pathId), data, sizeBytes);
    g_gsGifPath = static_cast<int>(pathId);
    m_processFn(data, sizeBytes);
    busy = false;
    for (size_t i = 0; i < m_queue.size(); ++i) // submitted while it ran: in order
    {
        auto &pkt = m_queue[i];
        if (!pkt.data.empty())
        {
            gifLogPacket(static_cast<int>(pkt.pathId), pkt.data.data(), static_cast<uint32_t>(pkt.data.size()));
            g_gsGifPath = static_cast<int>(pkt.pathId);
            m_processFn(pkt.data.data(), static_cast<uint32_t>(pkt.data.size()));
        }
    }
    for (auto &pkt : m_queue)
        if (t_spare.size() < 64 && pkt.data.capacity() && pkt.data.capacity() <= (1u << 20))
            t_spare.push_back(std::move(pkt.data));
    m_queue.clear();
}

uint8_t GifArbiter::pathPriority(GifPathId id)
{
    return static_cast<uint8_t>(id);
}

// Item 39n (halogen savestates): queued packets (non-empty only if something
// was submitted re-entrantly while a drain was running).
void GifArbiter::writeState(ps2x::SavestateWriter &writer) const
{
    writer.u32(m_queue.size());
    for (const auto &pkt : m_queue)
    {
        writer.u8(static_cast<uint32_t>(pkt.pathId));
        writer.u8((pkt.path2DirectHl ? 1u : 0u) | (pkt.path3Image ? 2u : 0u));
        writer.u32(pkt.data.size());
        writer.raw(pkt.data.data(), pkt.data.size());
    }
}

bool GifArbiter::readState(ps2x::SavestateReader &reader)
{
    const uint64_t count = reader.u32();
    m_queue.clear();
    for (uint64_t i = 0; i < count && reader.ok(); ++i)
    {
        GifArbiterPacket pkt;
        pkt.pathId = static_cast<GifPathId>(reader.u8());
        const uint32_t flags = reader.u8();
        pkt.path2DirectHl = (flags & 1u) != 0;
        pkt.path3Image = (flags & 2u) != 0;
        const uint64_t size = reader.u32();
        pkt.data.resize(static_cast<size_t>(size));
        if (!pkt.data.empty())
            reader.raw(pkt.data.data(), pkt.data.size());
    }
    if (!reader.ok())
    {
        std::fprintf(stderr, "[GifArbiter] savestate: truncated queue (%llu packets)\n",
                     static_cast<unsigned long long>(count));
        return false;
    }
    return true;
}
