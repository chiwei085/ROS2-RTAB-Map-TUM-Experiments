#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace tum_dataset_tools
{

struct FrameEntry
{
    double timestamp;
    std::string relative_path;
};

struct FramePair
{
    FrameEntry rgb;
    FrameEntry depth;
};

inline std::vector<FrameEntry> parse_index_file(const std::string& path) {
    std::ifstream input(path);
    if (!input.is_open()) {
        throw std::runtime_error("Cannot open index file: " + path);
    }

    std::vector<FrameEntry> entries;
    std::string line;
    while (std::getline(input, line)) {
        if (line.empty() || line[0] == '#') {
            continue;
        }
        std::istringstream stream(line);
        FrameEntry entry{};
        if (!(stream >> entry.timestamp >> entry.relative_path)) {
            throw std::runtime_error("Malformed index line in " + path + ": " +
                                     line);
        }
        entries.push_back(entry);
    }
    return entries;
}

inline std::vector<FramePair> associate_frames(
    const std::vector<FrameEntry>& rgb_entries,
    const std::vector<FrameEntry>& depth_entries, double max_diff) {
    std::vector<FramePair> pairs;
    std::size_t depth_index = 0;

    for (const auto& rgb : rgb_entries) {
        while (depth_index + 1 < depth_entries.size() &&
               std::abs(depth_entries[depth_index + 1].timestamp -
                        rgb.timestamp) <=
                   std::abs(depth_entries[depth_index].timestamp -
                            rgb.timestamp)) {
            ++depth_index;
        }

        if (depth_index >= depth_entries.size()) {
            break;
        }

        const auto& depth = depth_entries[depth_index];
        if (std::abs(depth.timestamp - rgb.timestamp) <= max_diff) {
            pairs.push_back(FramePair{rgb, depth});
        }
    }

    return pairs;
}

inline std::int32_t to_sec(double stamp) {
    return static_cast<std::int32_t>(std::floor(stamp));
}

inline std::uint32_t to_nanosec(double stamp) {
    const auto sec = std::floor(stamp);
    const auto nsec =
        static_cast<std::uint32_t>(std::llround((stamp - sec) * 1e9));
    return nsec == 1000000000U ? 999999999U : nsec;
}

}  // namespace tum_dataset_tools
