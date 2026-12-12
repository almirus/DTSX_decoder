#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace dtsx_decode {

struct ChannelLayout {
    std::string name;
    std::string ffmpeg_name;
    std::vector<std::string> channels;
    std::uint32_t wave_mask = 0;
    // Preserve explicit P2 physical labels (SL at110deg, LSS at90deg,
    // BL at150deg) instead of applying conventional layout aliases.
    bool native_speaker_names = false;
    // Optional P2 physical bit for each output slot. Covers native positions
    // without a conventional channel name and preserves explicit slot order.
    std::vector<std::uint32_t> native_speakers;
};

std::optional<ChannelLayout> find_layout(const std::string& name);
std::optional<ChannelLayout> find_layout_by_ffmpeg_name(const std::string& name);
std::string supported_layouts_text();
std::string join_channel_names(const ChannelLayout& layout);
ChannelLayout dolby_ordered_layout(const ChannelLayout& layout);
std::uint32_t wave_mask_for_channel(std::string_view channel) noexcept;

} // namespace dtsx_decode
