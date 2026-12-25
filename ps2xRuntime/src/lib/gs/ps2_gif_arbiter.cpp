#include "runtime/gs/ps2_gif_arbiter.h"
#include <algorithm>
#include <cstring>

#include <cstdio>
#include <cstdlib>
extern int g_vifLogFrame;

// [tmp] gso: per-packet GS-arrival log (path, TEX0 tbp0, BITBLTBUF dbp, image qw) for one frame
int gsoFrame()
{
    static int f = -2;
    if (f == -2)
    {
        const char *e = std::getenv("HALOGEN_GSO_F");
        f = e ? std::atoi(e) : -1;
    }
    return f;
}

void gsoLogPacket(int path, const uint8_t *d, uint32_t n)
{
    static int dbg = 0;
    static int calls = 0;
    if ((++calls & 0xffff) == 1)
        std::fprintf(stderr, "[tmp] GSO alive calls=%d f=%d want=%d\n", calls, g_vifLogFrame, gsoFrame());
    if (gsoFrame() >= 0 && dbg < 3 && g_vifLogFrame >= gsoFrame() - 5)
        std::fprintf(stderr, "[tmp] GSO dbg f=%d want=%d\n", g_vifLogFrame, gsoFrame()), ++dbg;
    if (gsoFrame() < 0 || g_vifLogFrame != gsoFrame())
        return;
    std::fprintf(stderr, "[tmp] GSO P%d n=%u", path, n);
    { // [tmp] gso: save each packet uploading to HALOGEN_GSO_DBP
        static const int want = std::getenv("HALOGEN_GSO_DBP") ? std::atoi(std::getenv("HALOGEN_GSO_DBP")) : -1;
        static int saved = 0;
        if (want >= 0 && n >= 96 && saved < 8)
        {
            uint64_t v;
            std::memcpy(&v, d + 16, 8);
            if (static_cast<int>((v >> 32) & 0x3fff) == want || n > 4096)
            {
                char path[96];
                std::snprintf(path, sizeof(path), "/tmp/frames_gso_pay_%d.bin", saved++);
                if (FILE *f = std::fopen(path, "wb"))
                {
                    std::fwrite(d, 1, n, f);
                    std::fclose(f);
                }
            }
        }
    }
    uint32_t pos = 0;
    while (pos + 16 <= n)
    {
        uint64_t lo, hi;
        std::memcpy(&lo, d + pos, 8);
        std::memcpy(&hi, d + pos + 8, 8);
        pos += 16;
        const uint32_t nloop = lo & 0x7fff, flg = (lo >> 58) & 3, nreg = ((lo >> 60) & 0xf) ? ((lo >> 60) & 0xf) : 16;
        if (flg == 0)
        {
            for (uint32_t l = 0; l < nloop; ++l)
                for (uint32_t r = 0; r < nreg && pos + 16 <= n; ++r, pos += 16)
                {
                    const uint32_t reg = (hi >> (r * 4)) & 0xf;
                    uint64_t v, a;
                    std::memcpy(&v, d + pos, 8);
                    std::memcpy(&a, d + pos + 8, 8);
                    const uint32_t addr = reg == 0xe ? (a & 0xff) : (reg == 6 ? 6u : 0xffu);
                    if (addr == 6 || addr == 7)
                        std::fprintf(stderr, " T%u=%u/w%u/p%u/%ux%u/c%u/cp%u/cld%u", addr - 5, (uint32_t)(v & 0x3fff),
                                     (uint32_t)((v >> 14) & 0x3f), (uint32_t)((v >> 20) & 0x3f),
                                     1u << ((v >> 26) & 0xf), 1u << ((v >> 30) & 0xf),
                                     (uint32_t)((v >> 37) & 0x3fff), (uint32_t)((v >> 51) & 0xf), (uint32_t)((v >> 61) & 7));
                    else if (addr == 8 || addr == 9)
                        std::fprintf(stderr, " C%u=%llx", addr - 7, (unsigned long long)v);
                    else if (addr == 0x51)
                        std::fprintf(stderr, " XY=%u,%u", (uint32_t)((v >> 32) & 0x7ff), (uint32_t)((v >> 48) & 0x7ff));
                    else if (addr == 0x50)
                        std::fprintf(stderr, " B=%u/w%u/p%u", (uint32_t)((v >> 32) & 0x3fff),
                                     (uint32_t)((v >> 48) & 0x3f), (uint32_t)((v >> 56) & 0x3f));
                    else if (addr == 0x3f)
                        std::fprintf(stderr, " TFL");
                }
        }
        else if (flg == 1)
        {
            pos += ((nloop * nreg + 1) / 2) * 16;
            std::fprintf(stderr, " R%u", nloop);
        }
        else
        {
            pos += nloop * 16;
            std::fprintf(stderr, " I%u", nloop);
        }
        if (lo & 0x8000)
            std::fprintf(stderr, " E");
    }
    std::fprintf(stderr, "\n");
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

void GifArbiter::submit(GifPathId pathId, const uint8_t *data, uint32_t sizeBytes, bool path2DirectHl)
{
    if (!data || sizeBytes < 16 || !m_processFn)
        return;

    GifArbiterPacket pkt;
    pkt.pathId = pathId;
    pkt.path2DirectHl = (pathId == GifPathId::Path2) && path2DirectHl;
    pkt.path3Image = (pathId == GifPathId::Path3) && isImagePacket(data, sizeBytes);
    pkt.data.resize(sizeBytes);
    std::memcpy(pkt.data.data(), data, sizeBytes);
    m_queue.push_back(std::move(pkt));
}

void GifArbiter::drain()
{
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
            gsoLogPacket(static_cast<int>(pkt.pathId), pkt.data.data(), static_cast<uint32_t>(pkt.data.size()));
            m_processFn(pkt.data.data(), static_cast<uint32_t>(pkt.data.size()));
        }
    }
    m_queue.clear();
}

uint8_t GifArbiter::pathPriority(GifPathId id)
{
    return static_cast<uint8_t>(id);
}
