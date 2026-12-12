#pragma once

namespace dtsx::io {

// DSP1 ACE (-1020) and DSP2 renderer (-1021) failures reset the stream parser.
// The outer player keeps the APE layout cache, upmix state and compensation
// across both codec and renderer failures.
// Subsequent non-sync
// frames return6000; the next successfully decoded sync enters DSP2 with
// frame-state1. A030/A2A4 then configures APE and requests SetParam11|2;
// dirty configuration drives SetParam12/3/2/10 before LnD processing.
// Ordinary sync frames in a running stream do not imply this transition.
class P2PlayerRecovery final {
public:
    void reset() noexcept { awaiting_sync_ = false; }

    void note_failure(int result) noexcept {
        if (result == -1020 || result == -1021) { awaiting_sync_ = true; }
    }

    [[nodiscard]] bool awaiting_sync() const noexcept { return awaiting_sync_; }

    // Call after native/codec validation, not merely after finding a sync
    // word: an invalid recovery frame must leave the recovery latch pending.
    bool consume_success(int result, bool sync_frame) noexcept {
        if (result == 0 && sync_frame && awaiting_sync_) {
            awaiting_sync_ = false;
            return true;
        }
        return false;
    }

private:
    bool awaiting_sync_ = false;
};

} // namespace dtsx::io
