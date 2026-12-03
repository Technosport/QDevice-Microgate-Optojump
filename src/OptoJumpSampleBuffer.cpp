#include "qdevice_optojump/OptoJumpSampleBuffer.hpp"

#include <algorithm>

namespace qdevice_optojump {

void OptoJumpSampleBuffer::configure(const RunningConfig& cfg, const LedFilter& filter) {
    std::lock_guard<std::mutex> lk(mutex_);
    engine_.configure(cfg, filter);
}

void OptoJumpSampleBuffer::start(std::chrono::steady_clock::time_point stream_start_time) {
    std::lock_guard<std::mutex> lk(mutex_);
    queue_.clear();
    engine_.reset();
    streaming_ = true;
    overflowed_ = false;
    stream_start_time_ = stream_start_time;
    has_base_device_time_ = false;
    base_device_time_ms_ = 0;
    next_sample_ms_ = 0;
    total_dropped_frames_ = 0;
}

void OptoJumpSampleBuffer::stop() {
    std::lock_guard<std::mutex> lk(mutex_);
    if (streaming_) {
        const auto now = std::chrono::steady_clock::now();
        if (now > stream_start_time_) {
            const auto elapsed_ms =
                std::chrono::duration_cast<std::chrono::milliseconds>(now - stream_start_time_).count();
            if (elapsed_ms > 0) {
                const uint64_t final_target_ms = static_cast<uint64_t>(elapsed_ms - 1);
                if (final_target_ms >= next_sample_ms_) {
                    advanceToMsLocked(final_target_ms);
                }
            }
        }
    }
    streaming_ = false;
}

void OptoJumpSampleBuffer::reset() {
    std::lock_guard<std::mutex> lk(mutex_);
    queue_.clear();
    engine_.reset();
    streaming_ = false;
    overflowed_ = false;
    has_base_device_time_ = false;
    base_device_time_ms_ = 0;
    next_sample_ms_ = 0;
    total_dropped_frames_ = 0;
}

void OptoJumpSampleBuffer::advanceToMsLocked(uint64_t target_ms) {
    while (next_sample_ms_ <= target_ms) {
        if (queue_.size() >= kMaxBufferedSamples) {
            overflowed_ = true;
            return;
        }
        queue_.push_back(engine_.stepMs(next_sample_ms_));
        ++next_sample_ms_;
    }
}

void OptoJumpSampleBuffer::pushHardwareFrame(const FrameDelivery& delivery) {
    std::lock_guard<std::mutex> lk(mutex_);
    total_dropped_frames_ += delivery.dropped_frames_delta;

    if (!streaming_) {
        // Keep LED state up to date even when connected but not streaming (e.g. for Auto-Mask)
        engine_.applyFrameState(delivery.frame, total_dropped_frames_);
        return;
    }

    if (delivery.frame.header.ackClearTimer() || !has_base_device_time_) {
        base_device_time_ms_ = delivery.device_time_ms;
        has_base_device_time_ = true;
    }

    const uint64_t rel_ms = (delivery.device_time_ms >= base_device_time_ms_)
                                ? (delivery.device_time_ms - base_device_time_ms_)
                                : next_sample_ms_;

    // Fill any prior ms ticks with previous LED state BEFORE applying this frame's state changes
    if (rel_ms > next_sample_ms_) {
        advanceToMsLocked(rel_ms - 1);
    }

    // Apply this frame's LED/sync/header updates
    engine_.applyFrameState(delivery.frame, total_dropped_frames_);

    // Emit sample at rel_ms (if not already emitted by PC-clock catch-up)
    if (rel_ms >= next_sample_ms_) {
        advanceToMsLocked(rel_ms);
    }
}

bool OptoJumpSampleBuffer::drainSamples(std::chrono::steady_clock::time_point now,
                                        bool flush_all,
                                        std::vector<OptoJumpSample>& out) {
    std::lock_guard<std::mutex> lk(mutex_);
    out.clear();
    if (overflowed_) {
        return false;
    }

    // While streaming, if OptoJump is quiet (no LED changes between 1 Hz rollovers),
    // gently advance up to (PC elapsed - 15 ms jitter margin) so QTM gets steady 1000 Hz blocks.
    if (streaming_ && !flush_all && now > stream_start_time_) {
        const auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(now - stream_start_time_).count();
        constexpr int64_t kJitterMarginMs = 15;
        if (elapsed_ms > kJitterMarginMs) {
            const uint64_t pc_target_ms = static_cast<uint64_t>(elapsed_ms - kJitterMarginMs);
            if (pc_target_ms >= next_sample_ms_) {
                advanceToMsLocked(pc_target_ms);
            }
        }
    }

    if (overflowed_) {
        return false;
    }

    out.reserve(queue_.size());
    while (!queue_.empty()) {
        out.push_back(queue_.front());
        queue_.pop_front();
    }
    return true;
}

std::vector<uint16_t> OptoJumpSampleBuffer::currentlyInterruptedLeds() const {
    std::lock_guard<std::mutex> lk(mutex_);
    return engine_.currentlyInterruptedLeds();
}

std::vector<StepRecord> OptoJumpSampleBuffer::completedStepsSnapshot() const {
    std::lock_guard<std::mutex> lk(mutex_);
    return engine_.completedSteps();
}

uint64_t OptoJumpSampleBuffer::strobeGlitchFramesRejected() const {
    std::lock_guard<std::mutex> lk(mutex_);
    return engine_.strobeGlitchFramesRejected();
}

uint64_t OptoJumpSampleBuffer::totalDroppedFrames() const {
    std::lock_guard<std::mutex> lk(mutex_);
    return total_dropped_frames_;
}

bool OptoJumpSampleBuffer::overflowed() const {
    std::lock_guard<std::mutex> lk(mutex_);
    return overflowed_;
}

} // namespace qdevice_optojump
