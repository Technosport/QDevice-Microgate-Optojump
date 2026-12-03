#pragma once

#include "qdevice_optojump/OptoJumpFtdiClient.hpp"
#include "qdevice_optojump/RunningMetricsEngine.hpp"

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <mutex>
#include <vector>

namespace qdevice_optojump {

/// Thread-safe 1000 Hz sample buffer that converts OptoJump hardware frames
/// (continuous 1000 Hz OR event-driven + 1 Hz rollover) into a contiguous 1000 Hz stream for QTM.
class OptoJumpSampleBuffer {
public:
    static constexpr size_t kMaxBufferedSamples = 15000; // 15 s at 1000 Hz (> 10 s SDK requirement)

    void configure(const RunningConfig& cfg, const LedFilter& filter);
    void start(std::chrono::steady_clock::time_point stream_start_time);
    void stop();
    void reset();

    /// Push a hardware frame received from FTDI.
    void pushHardwareFrame(const FrameDelivery& delivery);

    /// Drain all samples currently ready up to `now` (minus small jitter margin) while streaming,
    /// or all remaining samples if `flush_all` is true (after stop).
    /// Returns false if buffer overflow occurred.
    bool drainSamples(std::chrono::steady_clock::time_point now,
                      bool flush_all,
                      std::vector<OptoJumpSample>& out);

    std::vector<uint16_t> currentlyInterruptedLeds() const;
    std::vector<StepRecord> completedStepsSnapshot() const;
    uint64_t strobeGlitchFramesRejected() const;
    uint64_t totalDroppedFrames() const;
    bool overflowed() const;

private:
    void advanceToMsLocked(uint64_t target_ms);

    mutable std::mutex mutex_;
    RunningMetricsEngine engine_;
    std::deque<OptoJumpSample> queue_;

    bool streaming_ = false;
    bool overflowed_ = false;
    std::chrono::steady_clock::time_point stream_start_time_{};

    bool has_base_device_time_ = false;
    uint64_t base_device_time_ms_ = 0;
    uint64_t next_sample_ms_ = 0;
    uint64_t total_dropped_frames_ = 0;
};

} // namespace qdevice_optojump
