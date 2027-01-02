#pragma once
// Item 39n (halogen): minimal binary serializer for savestates.
// Little-endian fixed-width primitives; blobs are raw bytes. The halogen side
// frames these blobs into a TLV file (src/savestate.cpp); the runtime classes
// below append/read their own section so the layout stays next to the state.
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <vector>

namespace ps2x
{
    class SavestateWriter
    {
    public:
        void u8(uint32_t value) { m_buf.push_back(static_cast<char>(value & 0xFFu)); }
        void u16(uint32_t value)
        {
            for (int i = 0; i < 2; ++i)
                m_buf.push_back(static_cast<char>((value >> (8 * i)) & 0xFFu));
        }
        void u32(uint64_t value)
        {
            for (int i = 0; i < 4; ++i)
                m_buf.push_back(static_cast<char>((value >> (8 * i)) & 0xFFu));
        }
        void u64(uint64_t value)
        {
            for (int i = 0; i < 8; ++i)
                m_buf.push_back(static_cast<char>((value >> (8 * i)) & 0xFFu));
        }
        void i32(int32_t value) { u32(static_cast<uint32_t>(value)); }
        void f32(float value)
        {
            uint32_t bits = 0;
            std::memcpy(&bits, &value, sizeof(bits));
            u32(bits);
        }
        void raw(const void *data, size_t size)
        {
            const char *src = static_cast<const char *>(data);
            m_buf.insert(m_buf.end(), src, src + size);
        }
        // A struct with no padding assumptions: copied as-is (padding bytes are
        // whatever the object holds; nothing compares them).
        template <typename T> void pod(const T &value) { raw(&value, sizeof(T)); }
        const std::vector<char> &buffer() const { return m_buf; }

    private:
        std::vector<char> m_buf;
    };

    class SavestateReader
    {
    public:
        SavestateReader(const char *data, size_t size) : m_base(data), m_pos(data), m_end(data + size) {}

        bool ok() const { return m_failed == false; }
        // Raw navigation for TLV framing (halogen item 39n): position/size of
        // the whole blob, and skipping a section payload.
        size_t position() const { return static_cast<size_t>(m_pos - m_base); }
        size_t size() const { return static_cast<size_t>(m_end - m_base); }
        void skip(size_t count)
        {
            if (count > size() - position())
            {
                m_pos = m_end;
                m_failed = true;
                return;
            }
            m_pos += count;
        }
        uint32_t u8()
        {
            uint8_t value = 0;
            if (!take(value))
                return 0;
            return value;
        }
        uint32_t u16()
        {
            uint8_t lo = 0, hi = 0;
            if (!take(lo) || !take(hi))
                return 0;
            return static_cast<uint32_t>(lo) | (static_cast<uint32_t>(hi) << 8);
        }
        uint64_t u32()
        {
            uint64_t value = 0;
            if (!take32(value))
                return 0;
            return value;
        }
        uint64_t u64()
        {
            uint64_t value = 0;
            if (!take64(value))
                return 0;
            return value;
        }
        int32_t i32() { return static_cast<int32_t>(u32()); }
        float f32()
        {
            const uint32_t bits = static_cast<uint32_t>(u32());
            float value = 0.0f;
            std::memcpy(&value, &bits, sizeof(value));
            return value;
        }
        void raw(void *dst, size_t size)
        {
            if (m_pos + size > m_end)
            {
                m_pos = m_end;
                m_failed = true;
                return;
            }
            std::memcpy(dst, m_pos, size);
            m_pos += size;
        }
        template <typename T> void pod(T &value) { raw(&value, sizeof(T)); }

    private:
        bool take(uint8_t &value)
        {
            if (m_pos >= m_end)
            {
                m_failed = true;
                return false;
            }
            value = static_cast<uint8_t>(*m_pos++);
            return true;
        }
        bool take32(uint64_t &value)
        {
            uint8_t bytes[4] = {};
            for (int i = 0; i < 4; ++i)
                if (!take(bytes[i]))
                    return false;
            value = 0;
            for (int i = 0; i < 4; ++i)
                value |= static_cast<uint64_t>(bytes[i]) << (8 * i);
            return true;
        }
        bool take64(uint64_t &value)
        {
            uint8_t bytes[8] = {};
            for (int i = 0; i < 8; ++i)
                if (!take(bytes[i]))
                    return false;
            value = 0;
            for (int i = 0; i < 8; ++i)
                value |= static_cast<uint64_t>(bytes[i]) << (8 * i);
            return true;
        }

        const char *m_base = nullptr;
        const char *m_pos = nullptr;
        const char *m_end = nullptr;
        bool m_failed = false;
    };
} // namespace ps2x
