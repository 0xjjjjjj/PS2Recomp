#pragma once

// VirtualDisc lays out a host directory tree (a PS2 disc extraction) as an
// in-memory ISO9660 volume: real directory pages, a PVD, and per-file LSNs.
// Both the IOP-side cdvd import dispatcher and the EE-side sceCd* host stubs
// resolve paths and sectors against it, so a single implementation produces
// consistent LBNs for sceCdSearchFile and sceCdRead.

#include "ps2x/iop/ps2_path.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <map>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <string>
#include <string_view>
#include <system_error>
#include <unordered_map>
#include <vector>

namespace ps2x::iop::detail
{
    namespace virtual_disc
    {
        constexpr uint32_t kSectorSize = 2048u;
        constexpr uint32_t kPrimaryVolumeDescriptorLsn = 16u;
        constexpr uint32_t kVolumeDescriptorTerminatorLsn = 17u;
        constexpr uint32_t kFirstDirectoryLsn = 20u;

        inline uint32_t alignSectors(uint64_t bytes)
        {
            return static_cast<uint32_t>((bytes + kSectorSize - 1u) / kSectorSize);
        }

        inline void writeLe16(uint8_t *destination, uint16_t value)
        {
            destination[0] = static_cast<uint8_t>(value);
            destination[1] = static_cast<uint8_t>(value >> 8u);
        }

        inline void writeBe16(uint8_t *destination, uint16_t value)
        {
            destination[0] = static_cast<uint8_t>(value >> 8u);
            destination[1] = static_cast<uint8_t>(value);
        }

        inline void writeLe32(uint8_t *destination, uint32_t value)
        {
            for (uint32_t i = 0u; i < 4u; ++i)
                destination[i] = static_cast<uint8_t>(value >> (i * 8u));
        }

        inline void writeBe32(uint8_t *destination, uint32_t value)
        {
            for (uint32_t i = 0u; i < 4u; ++i)
                destination[i] = static_cast<uint8_t>(value >> ((3u - i) * 8u));
        }

        inline void writeBoth16(uint8_t *destination, uint16_t value)
        {
            writeLe16(destination, value);
            writeBe16(destination + 2u, value);
        }

        inline void writeBoth32(uint8_t *destination, uint32_t value)
        {
            writeLe32(destination, value);
            writeBe32(destination + 4u, value);
        }
    }

    struct CdDiscLookup
    {
        uint32_t lsn = 0u;
        uint32_t size = 0u;
        bool directory = false;
        std::string name;
    };

    class VirtualDisc
    {
    public:
        bool built() const
        {
            return m_built;
        }
        bool valid() const
        {
            return m_built && m_valid;
        }

        // Resolves a PS2 path (e.g. "\BG\DATA" or "cdrom0:\bg\data\globsnd.lmp;1")
        // against the virtual volume. Case-insensitive per ISO9660.
        bool search(std::string_view guestPath, CdDiscLookup &out) const
        {
            if (!valid())
                return false;

            const ParsedPs2Path parsed = parsePs2Path(guestPath);
            if (!parsed || parsed.device != Ps2PathDevice::Cdrom)
                return false;

            size_t current = 0u;
            size_t begin = 0u;
            while (begin <= parsed.path.size())
            {
                const size_t end = parsed.path.find('/', begin);
                const size_t length = (end == std::string::npos) ? parsed.path.size() - begin : end - begin;
                const std::string_view component(parsed.path.data() + begin, length);
                begin = (end == std::string::npos) ? parsed.path.size() + 1u : end + 1u;

                if (component.empty() || component == ".")
                    continue;
                if (component == "..")
                    return false;

                const std::string wanted = normalizedIsoComponent(component);
                const auto child = std::find_if(m_nodes[current].children.begin(), m_nodes[current].children.end(),
                                                [&](size_t childIndex)
                                                {
                                                    return normalizedIsoComponent(m_nodes[childIndex].identifier) == wanted;
                                                });
                if (child == m_nodes[current].children.end())
                    return false;
                current = *child;
            }

            const Node &node = m_nodes[current];
            out.lsn = node.lsn;
            out.size = node.size;
            out.directory = node.directory;
            out.name = normalizedIsoComponent(node.identifier);
            return true;
        }

        // Reads one 2048-byte sector (metadata or file contents, zero-filled gaps).
        bool readSector(uint32_t lsn, uint8_t *dst) const
        {
            if (!valid())
                return false;

            std::memset(dst, 0, virtual_disc::kSectorSize);
            const auto metadata = m_metadataSectors.find(lsn);
            if (metadata != m_metadataSectors.end())
            {
                std::memcpy(dst, metadata->second.data(), virtual_disc::kSectorSize);
                return true;
            }

            const Node *node = nodeForSector(lsn);
            if (!node)
                return lsn < m_volumeSectors;

            auto streamIt = m_fileStreams.find(node->lsn);
            if (streamIt == m_fileStreams.end())
            {
                auto stream = std::make_unique<std::ifstream>(node->hostPath, std::ios::binary);
                if (!stream->is_open())
                    return false;
                streamIt = m_fileStreams.emplace(node->lsn, std::move(stream)).first;
            }

            const uint64_t offset = static_cast<uint64_t>(lsn - node->lsn) * virtual_disc::kSectorSize;
            const uint64_t wanted = std::min<uint64_t>(virtual_disc::kSectorSize,
                                                       static_cast<uint64_t>(node->size) - offset);
            streamIt->second->seekg(static_cast<std::streamoff>(offset), std::ios::beg);
            streamIt->second->read(reinterpret_cast<char *>(dst), static_cast<std::streamsize>(wanted));
            return streamIt->second->gcount() == static_cast<std::streamsize>(wanted);
        }

        bool hasLsn(uint32_t lsn) const
        {
            return valid() && lsn < m_volumeSectors;
        }

        uint32_t volumeSectors() const
        {
            return m_volumeSectors;
        }

        void reset()
        {
            m_built = false;
            m_valid = false;
            m_root.clear();
            m_volumeSectors = 0u;
            m_nodes.clear();
            m_metadataSectors.clear();
            m_fileStreams.clear();
        }

        bool ensureBuilt(const std::filesystem::path &cdRoot)
        {
            if (m_built && m_root == cdRoot)
                return m_valid;
            reset();
            m_root = cdRoot;
            m_built = true;
            return ensureBuiltImpl(cdRoot);
        }

    private:
        struct Node
        {
            std::filesystem::path hostPath;
            std::string identifier;
            size_t parent = 0u;
            bool directory = false;
            uint32_t lsn = 0u;
            uint32_t size = 0u;
            uint32_t sectors = 0u;
            std::vector<size_t> children;
        };

        static std::string isoName(const std::filesystem::path &path, bool directory)
        {
            std::string name = path.filename().string();
            for (char &character : name)
            {
                const unsigned char byte = static_cast<unsigned char>(character);
                character = byte < 0x80u ? static_cast<char>(std::toupper(byte)) : '_';
            }
            if (name.size() > 200u)
                name.resize(200u);
            if (!directory && name.find(';') == std::string::npos)
                name += ";1";
            return name;
        }

        static std::string normalizedIsoComponent(std::string_view value)
        {
            std::string result(value);
            const size_t semicolon = result.rfind(';');
            if (semicolon != std::string::npos && semicolon + 1u < result.size() &&
                std::all_of(result.begin() + static_cast<std::ptrdiff_t>(semicolon + 1u), result.end(),
                            [](unsigned char ch)
                            { return std::isdigit(ch) != 0; }))
            {
                result.resize(semicolon);
            }
            std::transform(result.begin(), result.end(), result.begin(),
                           [](unsigned char ch)
                           { return static_cast<char>(std::toupper(ch)); });
            return result;
        }

        static size_t directoryRecordSize(size_t identifierSize)
        {
            const size_t unpadded = 33u + identifierSize;
            return unpadded + (unpadded & 1u);
        }

        static uint32_t directoryBytesFor(const std::vector<size_t> &identifierSizes)
        {
            uint64_t cursor = 0u;
            for (const size_t identifierSize : identifierSizes)
            {
                const uint64_t recordSize = directoryRecordSize(identifierSize);
                const uint64_t sectorOffset = cursor % virtual_disc::kSectorSize;
                if (sectorOffset + recordSize > virtual_disc::kSectorSize)
                    cursor += virtual_disc::kSectorSize - sectorOffset;
                cursor += recordSize;
            }
            return static_cast<uint32_t>(std::max<uint64_t>(virtual_disc::kSectorSize,
                                                            virtual_disc::alignSectors(cursor) * virtual_disc::kSectorSize));
        }

        static size_t writeDirectoryRecord(uint8_t *destination,
                                           uint32_t lsn,
                                           uint32_t size,
                                           bool directory,
                                           const uint8_t *identifier,
                                           size_t identifierSize)
        {
            const size_t recordSize = directoryRecordSize(identifierSize);
            std::memset(destination, 0, recordSize);
            destination[0] = static_cast<uint8_t>(recordSize);
            virtual_disc::writeBoth32(destination + 2u, lsn);
            virtual_disc::writeBoth32(destination + 10u, size);
            destination[25] = directory ? 2u : 0u;
            virtual_disc::writeBoth16(destination + 28u, 1u);
            destination[32] = static_cast<uint8_t>(identifierSize);
            std::memcpy(destination + 33u, identifier, identifierSize);
            return recordSize;
        }

        // Lists one directory level of several host trees merged by ISO name: the first tree
        // holding a file wins; same-named directories merge (a DVD-9's layer-1 extraction).
        bool addDirectoryRec(size_t parent, const std::vector<std::filesystem::path> &paths)
        {
            struct Merged
            {
                std::filesystem::path hostPath;
                bool directory = false;
                uint64_t size = 0u;
                std::vector<std::filesystem::path> dirPaths;
            };
            std::map<std::string, Merged> merged;
            for (const std::filesystem::path &path : paths)
            {
                std::error_code error;
                for (
                    std::filesystem::directory_iterator iterator(path, std::filesystem::directory_options::skip_permission_denied, error),
                    end;
                    !error && iterator != end;
                    iterator.increment(error))
                {
                    const std::filesystem::directory_entry &entry = *iterator;
                    std::error_code entryError;
                    if (entry.is_symlink(entryError))
                        continue;
                    entryError.clear();
                    const bool directory = entry.is_directory(entryError);
                    if (entryError || (!directory && !entry.is_regular_file(entryError)) || entryError)
                        continue;
                    const std::string name = isoName(entry.path(), directory);
                    auto found = merged.find(name);
                    if (found != merged.end())
                    {
                        if (directory && found->second.directory)
                            found->second.dirPaths.push_back(entry.path());
                        continue;
                    }
                    Merged item;
                    item.hostPath = entry.path();
                    item.directory = directory;
                    if (directory)
                        item.dirPaths.push_back(entry.path());
                    else
                    {
                        item.size = entry.file_size(entryError);
                        if (entryError)
                            continue;
                    }
                    merged.emplace(name, std::move(item));
                }
            }

            for (auto &[name, item] : merged)
            {
                Node node;
                node.hostPath = item.hostPath;
                node.identifier = name;
                node.parent = parent;
                node.directory = item.directory;
                if (!item.directory)
                    node.size = static_cast<uint32_t>(std::min<uint64_t>(item.size, std::numeric_limits<uint32_t>::max()));
                const size_t index = m_nodes.size();
                m_nodes.push_back(std::move(node));
                m_nodes[parent].children.push_back(index);
                if (item.directory && !addDirectoryRec(index, item.dirPaths))
                    return false;
            }
            return true;
        }

        // Second-layer tree merged under the cd root: $PS2X_CD_LAYER1, else "<root>-layer1".
        static std::filesystem::path layer1Root(const std::filesystem::path &rootPath)
        {
            std::error_code error;
            const char *env = std::getenv("PS2X_CD_LAYER1");
            if (env != nullptr && *env != '\0')
                return std::filesystem::is_directory(env, error) ? std::filesystem::path(env) : std::filesystem::path();
            std::filesystem::path trimmed = rootPath;
            if (!trimmed.has_filename())
                trimmed = trimmed.parent_path();
            std::filesystem::path sibling = trimmed;
            sibling += "-layer1";
            return std::filesystem::is_directory(sibling, error) ? sibling : std::filesystem::path();
        }

        const Node *nodeForSector(uint32_t lsn) const
        {
            for (const Node &node : m_nodes)
            {
                if (!node.directory && lsn >= node.lsn && lsn < node.lsn + node.sectors)
                    return &node;
            }
            return nullptr;
        }

        bool ensureBuiltImpl(const std::filesystem::path &rootPath)
        {
            std::error_code error;
            if (!std::filesystem::is_directory(rootPath, error) || error)
                return false;

            m_nodes.clear();
            m_metadataSectors.clear();
            m_fileStreams.clear();
            Node root;
            root.hostPath = rootPath;
            root.identifier.clear();
            root.parent = 0u;
            root.directory = true;
            m_nodes.push_back(std::move(root));
            std::vector<std::filesystem::path> roots = {rootPath};
            const std::filesystem::path layer1 = layer1Root(rootPath);
            if (!layer1.empty())
            {
                roots.push_back(layer1);
                std::fprintf(stderr, "[virtual-disc] layer 1 merged from %s\n", layer1.string().c_str());
            }
            if (!addDirectoryRec(0u, roots))
                return false;

            for (Node &node : m_nodes)
            {
                if (!node.directory)
                    continue;
                std::vector<size_t> identifierSizes = {1u, 1u};
                identifierSizes.reserve(node.children.size() + 2u);
                for (const size_t child : node.children)
                    identifierSizes.push_back(m_nodes[child].identifier.size());
                node.size = directoryBytesFor(identifierSizes);
                node.sectors = node.size / virtual_disc::kSectorSize;
            }

            uint32_t cursor = virtual_disc::kFirstDirectoryLsn;
            for (Node &node : m_nodes)
            {
                if (!node.directory)
                    continue;
                node.lsn = cursor;
                cursor += node.sectors;
            }
            for (Node &node : m_nodes)
            {
                if (node.directory)
                    continue;
                node.lsn = cursor;
                node.sectors = virtual_disc::alignSectors(node.size);
                cursor += node.sectors;
            }
            m_volumeSectors = std::max<uint32_t>(cursor, 32u);

            std::array<uint8_t, virtual_disc::kSectorSize> primary{};
            primary[0] = 1u;
            std::memcpy(primary.data() + 1u, "CD001", 5u);
            primary[6] = 1u;
            std::memset(primary.data() + 8u, ' ', 32u);
            std::memcpy(primary.data() + 8u, "PS2XRECOMP", 10u);
            std::memset(primary.data() + 40u, ' ', 32u);
            std::memcpy(primary.data() + 40u, "PS2X VIRTUAL DISC", 17u);
            virtual_disc::writeBoth32(primary.data() + 80u, m_volumeSectors);
            virtual_disc::writeBoth16(primary.data() + 120u, 1u);
            virtual_disc::writeBoth16(primary.data() + 124u, 1u);
            virtual_disc::writeBoth16(primary.data() + 128u, static_cast<uint16_t>(virtual_disc::kSectorSize));
            const uint8_t rootIdentifier = 0u;
            (void)writeDirectoryRecord(primary.data() + 156u, m_nodes[0].lsn, m_nodes[0].size, true, &rootIdentifier, 1u);
            primary[881] = 1u;
            m_metadataSectors[virtual_disc::kPrimaryVolumeDescriptorLsn] = primary;

            std::array<uint8_t, virtual_disc::kSectorSize> terminator{};
            terminator[0] = 255u;
            std::memcpy(terminator.data() + 1u, "CD001", 5u);
            terminator[6] = 1u;
            m_metadataSectors[virtual_disc::kVolumeDescriptorTerminatorLsn] = terminator;

            for (size_t nodeIndex = 0u; nodeIndex < m_nodes.size(); ++nodeIndex)
            {
                const Node &node = m_nodes[nodeIndex];
                if (!node.directory)
                    continue;
                std::vector<uint8_t> bytes(node.size, 0u);
                size_t offset = 0u;
                const auto appendRecord = [&](const Node &entry, const uint8_t *identifier, size_t identifierSize)
                {
                    const size_t recordSize = directoryRecordSize(identifierSize);
                    const size_t sectorOffset = offset % virtual_disc::kSectorSize;
                    if (sectorOffset + recordSize > virtual_disc::kSectorSize)
                        offset += virtual_disc::kSectorSize - sectorOffset;
                    offset += writeDirectoryRecord(bytes.data() + offset,
                                                   entry.lsn,
                                                   entry.size,
                                                   entry.directory,
                                                   identifier,
                                                   identifierSize);
                };
                const uint8_t selfIdentifier = 0u;
                const uint8_t parentIdentifier = 1u;
                appendRecord(node, &selfIdentifier, 1u);
                appendRecord(m_nodes[node.parent], &parentIdentifier, 1u);
                for (const size_t childIndex : node.children)
                {
                    const Node &child = m_nodes[childIndex];
                    appendRecord(child, reinterpret_cast<const uint8_t *>(child.identifier.data()), child.identifier.size());
                }
                for (uint32_t sector = 0u; sector < node.sectors; ++sector)
                {
                    std::array<uint8_t, virtual_disc::kSectorSize> contents{};
                    std::memcpy(contents.data(), bytes.data() + sector * virtual_disc::kSectorSize, virtual_disc::kSectorSize);
                    m_metadataSectors[node.lsn + sector] = contents;
                }
            }

            m_valid = true;
            return true;
        }

        std::filesystem::path m_root;
        bool m_built = false;
        bool m_valid = false;
        uint32_t m_volumeSectors = 0u;
        std::vector<Node> m_nodes;
        std::unordered_map<uint32_t, std::array<uint8_t, virtual_disc::kSectorSize>> m_metadataSectors;
        mutable std::unordered_map<uint32_t, std::unique_ptr<std::ifstream>> m_fileStreams;
    };
}
