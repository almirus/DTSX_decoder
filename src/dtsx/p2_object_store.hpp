#pragma once

#include "dtsx/p2_object_metadata.hpp"
#include <cstddef>

namespace dtsx {

// MDChunk_UnpackMDChunk's object dispatch (Windows260A5..261A9,
// Homatic1AAF9C). These P2 builds own one metadata record and two update
// banks. A later eligible ID replaces that record; this is not an ID map.
// Inline banks make copies independent of the original owner's lifetime.
class P2ObjectStore final {
public:
    P2ObjectStore() noexcept { reset_record(); }

    // ResetObjMD clears the record/banks but preserves their allocation.
    // The containing store's new-object marker is outside that reset.
    void reset_record() noexcept {
        object_ = {};
        object_.object_id = 0;
        selected_ = false;
    }

    template<class Reader>
    [[nodiscard]] bool extract(Reader& source, const std::uint32_t* ids,
        std::size_t count, bool sync, std::uint32_t duration) noexcept {
        if (count && !ids) return false;
        if (sync) reset_record();
        for (std::size_t i = 0; i < count; ++i) {
            // Native does not consume object syntax for IDs below224.
            if (ids[i] < 224U) continue;
            new_object_ = true;
            selected_ = true;
            object_.object_id = ids[i];
            if (ids[i] == 256U) object_.static_object = true;
            // Every eligible list entry enters257E0 with initial=1, even
            // on a non-sync AU. Only the enclosing sync resets old fields.
            if (!parse_p2_channel_object_metadata(source, object_, true, duration)) return false;
        }
        return true;
    }

    // GetObjectMD compares the key even after reset. The public MDE wrapper
    // rejects IDs above256 before touching its output pointer.
    [[nodiscard]] const P2ChannelObjectMetadata* find(std::uint32_t id) const noexcept {
        return object_.object_id == id ? &object_ : nullptr;
    }
    [[nodiscard]] int get(std::uint32_t id, const P2ChannelObjectMetadata** output) const noexcept {
        if (!output || id > 256U) return -1001;
        *output = find(id);
        return *output ? 0 : -1014;
    }
    [[nodiscard]] const P2ChannelObjectMetadata* selected() const noexcept {
        return selected_ ? &object_ : nullptr;
    }
    [[nodiscard]] bool new_object() const noexcept { return new_object_; }

private:
    P2ChannelObjectMetadata object_;
    bool new_object_ = false;
    bool selected_ = false;
};

} // namespace dtsx
