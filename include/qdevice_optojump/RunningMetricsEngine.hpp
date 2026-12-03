#pragma once

#include "qdevice_optojump/OptoJumpProtocol.hpp"

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace qdevice_optojump {

enum class RunMode : uint8_t {
    Treadmill = 0,
    Overground = 1,
};

enum class RunDirection : uint8_t {
    OppositeSide = 0,  // Running away from the USB interface drum (Manual p. 72)
    InterfaceSide = 1, // Running toward the USB interface drum (Manual p. 72)
};

/// Official Microgate.Opto.API.Entities.StepLengthMode (Manual p. 117)
enum class StepLengthMode : uint8_t {
    TipToTip = 0,
    HeelToHeel = 1,
    TipToHeel = 2,
    HeelToTip = 3,
};

enum class SyncMode : uint8_t {
    UsbSoftware = 0,
    JackGreenNO = 1,
    JackBlueNC = 2,
};

/// Official OptoJump Next Running / Treadmill parameters (Manual pp. 72, 117, 156).
struct RunningConfig {
    RunMode mode = RunMode::Treadmill;
    RunDirection direction = RunDirection::OppositeSide;
    StepLengthMode step_length_mode = StepLengthMode::TipToTip;
    float treadmill_speed_kmh = 10.0f;

    int32_t min_contact_time_ms = 20;
    int32_t min_flight_time_ms = 20;
    int32_t max_flight_time_ms = 2000;
    float min_foot_length_cm = 0.0f; // 0 = disabled (Manual p. 117)
    int32_t gaitr_in_leds = 0;       // Manual p. 156: > N consecutive LEDs to enter contact
    int32_t gaitr_out_leds = 0;      // Manual p. 156: <= N consecutive LEDs to leave contact
    int32_t foot_flat_tol_leds = 1;  // OptoJump.Piede::_minLenFootFlat tolerance in LEDs
    bool reject_ir_strobe_glitches = true; // Reject isolated 1-3 ms IR strobe saturation frames (>150 LEDs or >=6 segments)

    SyncMode sync_mode = SyncMode::UsbSoftware;

    uint16_t total_leds = 96;
    float led_step_mm = 10.42f; // Exact OptojumpNext.exe LedsStep (1.042 cm = 10.42 mm for RES_96)
};

/// One finalized step record (1 row in step-by-step CSV export).
/// Contains strictly official OptoJump Next Run Data columns (Manual p. 186) + QTM timestamps.
struct StepRecord {
    int32_t step_number = 0;
    double foot_strike_s = 0.0;
    double toe_off_s = 0.0;

    float contact_time_s = 0.0f;      // TCont. [s]
    float flight_time_s = 0.0f;       // TFlight [s] (preceding flight phase)
    float step_time_s = 0.0f;         // Step Times [s] (FootStrike[n] - FootStrike[n-1])
    float pace_steps_per_s = 0.0f;    // Pace [step/s]
    float step_length_mm = 0.0f;      // Step Length [mm] (native QTM unit)
    float stride_length_mm = 0.0f;    // Stride Length [mm] (native QTM unit)
    float speed_m_s = 0.0f;           // Speed [m/s]
    float acceleration_m_s2 = 0.0f;   // Accelerations [m/s^2]

    float contact_phase_s = 0.0f;     // Contact Phase [s] (OptoJump.Piede::ContactPhase)
    float foot_flat_s = 0.0f;         // Foot Flat [s] (OptoJump.Piede::FootFlat)
    float propulsive_phase_s = 0.0f;  // Propulsive Phase [s] (OptoJump.Piede::PropulsivePhase)

    float foot_rear_mm = 0.0f;
    float foot_front_mm = 0.0f;
    float foot_length_mm = 0.0f;

    double last_sync_time_s = -1.0;   // -1 if no hardware trigger received yet
    float last_sync_sub_ms_us = 0.0f;
};

/// Single 1000 Hz (1 ms) sample exposed to Qualisys QTM.
/// Contains strictly raw FTDI hardware data + official OptoJump Next Run Data columns (Manual p. 186).
struct OptoJumpSample {
    uint64_t sample_index = 0;

    // Raw 1000 Hz hardware channels
    uint8_t contact = 0;
    uint8_t contact_filtered = 0;
    int32_t interrupted_led_count = 0;
    int32_t active_segments = 0;
    float foot_rear_mm = 0.0f;
    float foot_front_mm = 0.0f;
    float foot_contact_length_mm = 0.0f;

    // Hardware RX drum trigger jacks (62.5 us resolution)
    uint8_t input_blue = 0;
    uint8_t input_green = 0;
    uint8_t sync_edge = 0;
    float sync_sub_ms_us = 0.0f;

    // Complete raw LED bitmask (up to 192 LEDs = 6 x 32 bits)
    std::array<int32_t, 6> raw_led_mask = {0, 0, 0, 0, 0, 0};

    // Official OptoJump Next Run Data Columns (Manual p. 186, purely spatiotemporal)
    uint8_t step_event = 0;           // 1-ms pulse on exact sample a new StepRecord is finalized
    float contact_time_s = 0.0f;      // TCont. [s]
    float flight_time_s = 0.0f;       // TFlight [s]
    float step_time_s = 0.0f;         // Step Times [s]
    float pace_steps_per_s = 0.0f;    // Pace [step/s]
    float step_length_mm = 0.0f;      // Step Length [mm]
    float stride_length_mm = 0.0f;    // Stride Length [mm]
    float speed_m_s = 0.0f;           // Speed [m/s]
    float acceleration_m_s2 = 0.0f;   // Accelerations [m/s^2]
    float contact_phase_s = 0.0f;     // Contact Phase [s]
    float foot_flat_s = 0.0f;         // Foot Flat [s]
    float propulsive_phase_s = 0.0f;  // Propulsive Phase [s]
    int32_t step_counter = 0;         // RowNumber / step index

    // Hardware protocol diagnostics (directly from FTDI header/EOF)
    float sram_fill_pct = 0.0f;
    int32_t dropped_frames = 0;
    uint8_t low_battery = 0;
    uint8_t battery_supply = 0;
};

class RunningMetricsEngine {
public:
    RunningMetricsEngine();

    void configure(const RunningConfig& cfg, const LedFilter& filter);
    void reset();

    /// Update internal LED state from a parsed hardware frame (without advancing time).
    void applyFrameState(const ParsedFrame& frame, uint64_t total_dropped_frames);

    /// Apply raw 192-bit LED mask directly (for offline TSV reprocessing).
    void applyRawLedMask(const std::array<uint32_t, 6>& masks,
                         uint8_t input_blue,
                         uint8_t input_green,
                         uint8_t sync_edge,
                         float sync_sub_ms_us);

    /// Produce one 1000 Hz sample at `time_ms`, advancing the running state machine by 1 ms.
    OptoJumpSample stepMs(uint64_t time_ms);

    /// Inspect currently blocked LEDs (for Auto-Mask Blocked LEDs action).
    std::vector<uint16_t> currentlyInterruptedLeds() const;

    /// Completed step-by-step records accumulated since last reset().
    const std::vector<StepRecord>& completedSteps() const { return completed_steps_; }

    /// Number of 1-ms frames rejected by the IR strobe saturation glitch filter since last reset().
    uint64_t strobeGlitchFramesRejected() const { return strobe_glitch_frames_rejected_; }

    const RunningConfig& config() const { return cfg_; }

private:
    float ledIndexToOrientedMm(uint16_t led_idx) const;

    RunningConfig cfg_{};
    LedFilter filter_{};
    std::vector<uint8_t> led_state_;

    // Latest header / external sync state
    uint8_t input_blue_ = 0;
    uint8_t input_green_ = 0;
    uint8_t pending_sync_edge_ = 0;
    float pending_sync_sub_ms_us_ = 0.0f;
    uint8_t prev_sync_input_ = 0;
    double last_sync_time_s_ = -1.0;
    float last_sync_sub_ms_us_ = 0.0f;

    float sram_fill_pct_ = 0.0f;
    int32_t total_dropped_frames_ = 0;
    uint8_t low_battery_ = 0;
    uint8_t battery_supply_ = 0;

    // Filtered contact state machine
    bool in_contact_ = false;
    bool initialized_ = false;
    uint64_t state_start_ms_ = 0;

    // Exact FootStrike[n] - FootStrike[n-1] tracking (Manual p. 186)
    bool has_prev_foot_strike_ = false;
    uint64_t prev_foot_strike_ms_ = 0;
    uint64_t cur_foot_strike_ms_ = 0;
    bool cur_contact_has_valid_flight_ = false;
    float cur_contact_flight_s_ = 0.0f;

    // Footprint envelope + sub-phase tracking (OptoJump.Piede::CheckPiede2)
    bool has_cur_contact_bounds_ = false;
    float cur_contact_rear_mm_ = 0.0f;
    float cur_contact_front_mm_ = 0.0f;
    bool has_full_support_len_ = false;
    int32_t full_support_len_leds_ = 0;
    bool has_end_pressione_ = false;
    uint64_t end_pressione_ms_ = 0;
    bool has_start_rilascio_ = false;
    uint64_t start_rilascio_ms_ = 0;

    // Previous valid contact bounds / metrics
    bool has_prev_contact_bounds_ = false;
    float prev_contact_rear_mm_ = 0.0f;
    float prev_contact_front_mm_ = 0.0f;
    bool has_prev_step_length_ = false;
    float prev_step_length_mm_ = 0.0f;
    bool has_prev_speed_ = false;
    float prev_speed_m_s_ = 0.0f;

    // Sample-and-hold official Run Data metrics
    float last_contact_time_s_ = 0.0f;
    float last_flight_time_s_ = 0.0f;
    float last_step_time_s_ = 0.0f;
    float last_pace_steps_per_s_ = 0.0f;
    float last_step_length_mm_ = 0.0f;
    float last_stride_length_mm_ = 0.0f;
    float last_speed_m_s_ = 0.0f;
    float last_acceleration_m_s2_ = 0.0f;
    float last_contact_phase_s_ = 0.0f;
    float last_foot_flat_s_ = 0.0f;
    float last_propulsive_phase_s_ = 0.0f;
    int32_t step_counter_ = 0;

    // IR strobe glitch rejection (last-valid-sample hold for isolated 1-3 ms saturation frames)
    int32_t last_valid_count_ = 0;
    int32_t last_valid_segments_ = 0;
    int32_t last_valid_max_seg_len_ = 0;
    int32_t last_valid_min_led_ = -1;
    int32_t last_valid_max_led_ = -1;
    int32_t consecutive_strobe_ms_ = 0;
    uint64_t strobe_glitch_frames_rejected_ = 0;

    std::vector<StepRecord> completed_steps_;
};

/// Metadata written as comment header in step-by-step CSV exports.
struct StepExportMetadata {
    std::string device_serial;
    int bars_count = 1;
    RunningConfig config;
    std::string masked_leds;
    int32_t dropped_frames = 0;
    uint64_t strobe_glitch_frames_rejected = 0;
    std::string source_label; // e.g. "QTM Live Capture" or source TSV filename
};

/// Write a step-by-step table file (delimiter = '\t' for QTM-style .tsv, or ',' for .csv).
bool writeStepsTable(const std::string& file_path,
                     const std::vector<StepRecord>& steps,
                     const StepExportMetadata& meta,
                     char delimiter = '\t',
                     std::string* error_out = nullptr);

/// Write a clean, QTM-compatible tab-separated (.tsv) step-by-step file.
inline bool writeStepsTsv(const std::string& file_path,
                          const std::vector<StepRecord>& steps,
                          const StepExportMetadata& meta,
                          std::string* error_out = nullptr) {
    return writeStepsTable(file_path, steps, meta, '\t', error_out);
}

/// Write a clean comma-separated (.csv) step-by-step file.
inline bool writeStepsCsv(const std::string& file_path,
                          const std::vector<StepRecord>& steps,
                          const StepExportMetadata& meta,
                          std::string* error_out = nullptr) {
    return writeStepsTable(file_path, steps, meta, ',', error_out);
}

} // namespace qdevice_optojump
