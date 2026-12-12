#include "dtsx/frame_assembler.hpp"

#include "dtsx/frame_header.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <utility>

namespace dtsx {
namespace {

constexpr std::uint32_t kNativeCaptureCapacity = 4U * 1024U * 1024U;

bool is_extension(StreamPacking packing) noexcept {
    return packing == StreamPacking::ExtensionBigEndian
        || packing == StreamPacking::ExtensionLittleEndian;
}

bool is_14bit_core(StreamPacking packing) noexcept {
    return packing == StreamPacking::Core14BitBigEndian
        || packing == StreamPacking::Core14BitLittleEndian;
}

bool is_uhd(StreamPacking packing) noexcept {
    return packing == StreamPacking::DtsUhd;
}

} // namespace

FrameAssembler::FrameAssembler(SyncAlignment alignment) : scanner_(alignment) {}

std::optional<ElementaryFrame> FrameAssembler::push(std::uint8_t byte) {
    ++stream_bytes_seen_;
    if (!packing_) {
        const std::optional<SyncMatch> match = scanner_.push(byte);
        if (match) {
            start_frame(*match);
        }
        return std::nullopt;
    }

    bytes_.push_back(byte);
    if (uhd_swap_pairs_) {
        if ((bytes_.size() & 1U) != 0U) {
            return std::nullopt;
        }
        std::iter_swap(bytes_.end() - 2, bytes_.end() - 1);
    }
    if (expected_size_ == 0U && header_complete()) {
        if (!set_frame_size_from_header()) {
            clear_capture();
            return std::nullopt;
        }
        bytes_.reserve(expected_size_ + (uhd_swap_pairs_ ? expected_size_ & 1U : 0U));
    }
    if (expected_size_ == 0U || bytes_.size() < expected_size_) {
        return std::nullopt;
    }

    ElementaryFrame result;
    result.packing = *packing_;
    result.stream_offset = frame_offset_;
    // The final little-endian word can contain one byte of padding.
    bytes_.resize(expected_size_);
    result.bytes = std::move(bytes_);
    clear_capture();
    return result;
}

bool FrameAssembler::has_partial_frame() const noexcept {
    return packing_.has_value();
}

void FrameAssembler::reset() noexcept {
    clear_capture();
    stream_bytes_seen_ = 0;
}

void FrameAssembler::clear_capture() noexcept {
    scanner_.reset();
    packing_.reset();
    frame_offset_ = 0;
    expected_size_ = 0;
    uhd_header_min_size_ = 5U;
    uhd_swap_pairs_ = false;
    bytes_.clear();
}

bool FrameAssembler::header_complete() const noexcept {
    if (!packing_) {
        return false;
    }
    const std::size_t header_size = is_uhd(*packing_)
        ? uhd_header_min_size_
        : is_extension(*packing_)
        ? 12U
        : (is_14bit_core(*packing_) ? 10U : 8U);
    return bytes_.size() >= header_size;
}

bool FrameAssembler::set_frame_size_from_header() noexcept {
    if (!packing_) {
        return false;
    }
    if (is_uhd(*packing_)) {
        UhdFrameHeader header;
        const UhdHeaderParseResult result =
            parse_uhd_frame_header(bytes_, uhd_state_, header);
        if (result == UhdHeaderParseResult::NeedMoreData) {
            if (header.ftoc_size != 0U) {
                uhd_header_min_size_ = header.ftoc_size;
            }
            return true;
        }
        if (result != UhdHeaderParseResult::Complete) {
            return false;
        }
        expected_size_ = header.frame_size;
    } else if (is_extension(*packing_)) {
        std::array<std::uint8_t, 12> header{};
        std::copy_n(bytes_.begin(), header.size(), header.begin());
        const ExtensionFrameSizes sizes = unpack_extension_frame_sizes(header);
        if (sizes.header_size <= 10U || sizes.frame_size <= 10U
            || (sizes.frame_size & 3U) != 0U) {
            return false;
        }
        expected_size_ = sizes.frame_size;
    } else if (is_14bit_core(*packing_)) {
        std::array<std::uint8_t, 10> header{};
        std::copy_n(bytes_.begin(), header.size(), header.begin());
        expected_size_ = unpack_core_14bit_frame_size(
            header,
            *packing_ == StreamPacking::Core14BitLittleEndian);
        if (expected_size_ < header.size()) {
            return false;
        }
    } else {
        std::array<std::uint8_t, 8> header{};
        std::copy_n(bytes_.begin(), header.size(), header.begin());
        expected_size_ = unpack_core_frame_size(header);
        if (expected_size_ < header.size()) {
            return false;
        }
    }
    return expected_size_ <= kNativeCaptureCapacity;
}

void FrameAssembler::start_frame(const SyncMatch& match) {
    packing_ = match.packing;
    frame_offset_ = stream_bytes_seen_ - 4U;
    expected_size_ = 0;
    uhd_swap_pairs_ = match.sync_word == kUhdSyncFrameWord16LE
        || match.sync_word == kUhdNonSyncFrameWord16LE;
    const std::uint32_t word = match.sync_word == kUhdSyncFrameWord16LE
        ? kUhdSyncFrameWord
        : match.sync_word == kUhdNonSyncFrameWord16LE
        ? kUhdNonSyncFrameWord
        : match.sync_word;
    bytes_.assign({
        static_cast<std::uint8_t>(word >> 24U),
        static_cast<std::uint8_t>(word >> 16U),
        static_cast<std::uint8_t>(word >> 8U),
        static_cast<std::uint8_t>(word)});
}

} // namespace dtsx
