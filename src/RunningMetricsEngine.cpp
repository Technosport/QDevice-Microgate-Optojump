#include "qdevice_optojump/RunningMetricsEngine.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <sstream>

namespace qdevice_optojump {

RunningMetricsEngine::RunningMetricsEngine() {
    led_state_.assign(96, 0);
}

void RunningMetricsEngine::configure(const RunningConfig& cfg, const LedFilter& filter) {
    cfg_ = cfg;
    if (cfg_.total_leds == 0) {
        cfg_.total_leds = 96;
    }
    filter_ = filter;
    reset();
}

void RunningMetricsEngine::reset() {
    led_state_.assign(cfg_.total_leds, 0);
    input_blue_ = 0;
    input_green_ = 0;
    pending_sync_edge_ = 0;
    pending_sync_sub_ms_us_ = 0.0f;
    prev_sync_input_ = 0;
    last_sync_time_s_ = -1.0;
    last_sync_sub_ms_us_ = 0.0f;

    sram_fill_pct_ = 0.0f;
    total_dropped_frames_ = 0;
    low_battery_ = 0;
    battery_supply_ = 0;

    in_contact_ = false;
    initialized_ = false;
    state_start_ms_ = 0;

    has_prev_foot_strike_ = false;
    prev_foot_strike_ms_ = 0;
    cur_foot_strike_ms_ = 0;
    cur_contact_has_valid_flight_ = false;
    cur_contact_flight_s_ = 0.0f;

    has_cur_contact_bounds_ = false;
    cur_contact_rear_mm_ = 0.0f;
    cur_contact_front_mm_ = 0.0f;
    has_full_support_len_ = false;
    full_support_len_leds_ = 0;
    has_end_pressione_ = false;
    end_pressione_ms_ = 0;
    has_start_rilascio_ = false;
    start_rilascio_ms_ = 0;

    has_prev_contact_bounds_ = false;
    prev_contact_rear_mm_ = 0.0f;
    prev_contact_front_mm_ = 0.0f;
    has_prev_step_length_ = false;
    prev_step_length_mm_ = 0.0f;
    has_prev_speed_ = false;
    prev_speed_m_s_ = 0.0f;

    last_contact_time_s_ = 0.0f;
    last_flight_time_s_ = 0.0f;
    last_step_time_s_ = 0.0f;
    last_pace_steps_per_s_ = 0.0f;
    last_step_length_mm_ = 0.0f;
    last_stride_length_mm_ = 0.0f;
    last_speed_m_s_ = 0.0f;
    last_acceleration_m_s2_ = 0.0f;
    last_contact_phase_s_ = 0.0f;
    last_foot_flat_s_ = 0.0f;
    last_propulsive_phase_s_ = 0.0f;
    step_counter_ = 0;

    last_valid_count_ = 0;
    last_valid_segments_ = 0;
    last_valid_max_seg_len_ = 0;
    last_valid_min_led_ = -1;
    last_valid_max_led_ = -1;
    consecutive_strobe_ms_ = 0;
    strobe_glitch_frames_rejected_ = 0;

    completed_steps_.clear();
}

float RunningMetricsEngine::ledIndexToOrientedMm(uint16_t led_idx) const {
    if (cfg_.direction == RunDirection::InterfaceSide) {
        const uint16_t max_idx = (cfg_.total_leds > 0) ? static_cast<uint16_t>(cfg_.total_leds - 1u) : 0u;
        const uint16_t flipped = (led_idx <= max_idx) ? static_cast<uint16_t>(max_idx - led_idx) : 0u;
        return static_cast<float>(flipped) * cfg_.led_step_mm;
    }
    return static_cast<float>(led_idx) * cfg_.led_step_mm;
}

void RunningMetricsEngine::applyFrameState(const ParsedFrame& frame, uint64_t total_dropped_frames) {
    // OptoJump Next rxBarStatus is run-length encoded (RLE) per frame:
    // each entry (interrupted, position) sets the interval [position, next.position)
    // (or [position, total_leds) for the final entry), verified in Microgate.UsbLibrary LedFilter::Apply.
    if (!frame.rxBarStatus.empty()) {
        std::fill(led_state_.begin(), led_state_.end(), static_cast<uint8_t>(0));
        const size_t n_leds = led_state_.size();
        for (size_t k = 0; k < frame.rxBarStatus.size(); ++k) {
            const size_t start = std::min<size_t>(frame.rxBarStatus[k].position, n_leds);
            const size_t end = (k + 1 < frame.rxBarStatus.size())
                                   ? std::min<size_t>(frame.rxBarStatus[k + 1].position, n_leds)
                                   : n_leds;
            const uint8_t val = frame.rxBarStatus[k].interrupted ? 1u : 0u;
            for (size_t i = start; i < end; ++i) {
                led_state_[i] = val;
            }
        }
    }

    input_blue_ = frame.header.inputBlue() ? 1u : 0u;
    input_green_ = frame.header.inputGreen() ? 1u : 0u;
    low_battery_ = frame.header.lowBattery() ? 1u : 0u;
    battery_supply_ = frame.header.supplyFromBattery() ? 1u : 0u;
    sram_fill_pct_ = static_cast<float>(frame.eof.sramFillLevel()) * (100.0f / 127.0f);
    total_dropped_frames_ = static_cast<int32_t>(total_dropped_frames);

    // External jack events (62.5 us resolution)
    for (const auto& ev : frame.externalEvents) {
        if (cfg_.sync_mode == SyncMode::JackBlueNC && ev.ncContact) {
            pending_sync_edge_ = 1;
            pending_sync_sub_ms_us_ = ev.subMsOffsetUs;
        } else if (cfg_.sync_mode == SyncMode::JackGreenNO && !ev.ncContact) {
            pending_sync_edge_ = 1;
            pending_sync_sub_ms_us_ = ev.subMsOffsetUs;
        } else if (cfg_.sync_mode == SyncMode::UsbSoftware) {
            pending_sync_edge_ = 1;
            pending_sync_sub_ms_us_ = ev.subMsOffsetUs;
        }
    }

    // Fallback level-change detection on header inputs
    uint8_t cur_sync = 0;
    if (cfg_.sync_mode == SyncMode::JackGreenNO) {
        cur_sync = input_green_;
    } else if (cfg_.sync_mode == SyncMode::JackBlueNC) {
        cur_sync = input_blue_;
    }
    if (cur_sync != 0 && prev_sync_input_ == 0) {
        pending_sync_edge_ = 1;
    }
    prev_sync_input_ = cur_sync;
}

void RunningMetricsEngine::applyRawLedMask(const std::array<uint32_t, 6>& masks,
                                           uint8_t input_blue,
                                           uint8_t input_green,
                                           uint8_t sync_edge,
                                           float sync_sub_ms_us) {
    const size_t n_leds = led_state_.size();
    for (size_t i = 0; i < n_leds; ++i) {
        if (i < 192) {
            led_state_[i] = ((masks[i / 32] & (1u << (i % 32))) != 0u) ? 1u : 0u;
        } else {
            led_state_[i] = 0u;
        }
    }
    input_blue_ = input_blue;
    input_green_ = input_green;
    if (sync_edge != 0) {
        pending_sync_edge_ = 1;
        pending_sync_sub_ms_us_ = sync_sub_ms_us;
    }
}

OptoJumpSample RunningMetricsEngine::stepMs(uint64_t time_ms) {
    OptoJumpSample s;
    s.sample_index = time_ms;

    if (pending_sync_edge_ != 0) {
        last_sync_time_s_ = static_cast<double>(time_ms) * 0.001;
        last_sync_sub_ms_us_ = pending_sync_sub_ms_us_;
    }

    int32_t count = 0;
    int32_t segments = 0;
    bool in_seg = false;
    int32_t cur_seg_len = 0;
    int32_t max_seg_len = 0;

    int32_t min_led = -1;
    int32_t max_led = -1;

    std::array<uint32_t, 6> masks = {0, 0, 0, 0, 0, 0};

    const size_t n = led_state_.size();
    for (size_t i = 0; i < n; ++i) {
        const bool active = (led_state_[i] != 0) && !filter_.isMasked(static_cast<uint16_t>(i));
        if (active) {
            ++count;
            if (min_led < 0) min_led = static_cast<int32_t>(i);
            max_led = static_cast<int32_t>(i);

            if (i < 192) {
                masks[i / 32] |= (1u << (i % 32));
            }
            if (!in_seg) {
                in_seg = true;
                ++segments;
                cur_seg_len = 1;
            } else {
                ++cur_seg_len;
            }
            if (cur_seg_len > max_seg_len) {
                max_seg_len = cur_seg_len;
            }
        } else {
            in_seg = false;
            cur_seg_len = 0;
        }
    }

    for (size_t w = 0; w < 6; ++w) {
        s.raw_led_mask[w] = static_cast<int32_t>(masks[w]);
    }

    // Optional IR strobe saturation glitch rejection (preserves Raw Led Mask 0..5 untouched).
    // Physically impossible for human running: >150 LEDs (>1.56 m, or >total_leds-20 on 1-bar setups)
    // OR >=6 disjoint segments simultaneously, bounded to <=3 consecutive ms.
    if (cfg_.reject_ir_strobe_glitches) {
        const int32_t led_thresh = std::min<int32_t>(150, std::max<int32_t>(60, static_cast<int32_t>(cfg_.total_leds) - 20));
        const bool looks_like_strobe = (count > led_thresh) || (segments >= 6);
        if (looks_like_strobe && consecutive_strobe_ms_ < 3) {
            ++consecutive_strobe_ms_;
            ++strobe_glitch_frames_rejected_;
            count = last_valid_count_;
            segments = last_valid_segments_;
            max_seg_len = last_valid_max_seg_len_;
            min_led = last_valid_min_led_;
            max_led = last_valid_max_led_;
        } else {
            consecutive_strobe_ms_ = 0;
            last_valid_count_ = count;
            last_valid_segments_ = segments;
            last_valid_max_seg_len_ = max_seg_len;
            last_valid_min_led_ = min_led;
            last_valid_max_led_ = max_led;
        }
    }

    s.contact = (count > 0) ? 1u : 0u;
    s.interrupted_led_count = count;
    s.active_segments = segments;

    int32_t instant_span_leds = 0;
    if (count > 0 && min_led >= 0 && max_led >= 0) {
        const float p1 = ledIndexToOrientedMm(static_cast<uint16_t>(min_led));
        const float p2 = ledIndexToOrientedMm(static_cast<uint16_t>(max_led));
        s.foot_rear_mm = std::min(p1, p2);
        s.foot_front_mm = std::max(p1, p2);
        instant_span_leds = max_led - min_led; // Matches OptoJump.Piede::GetLunghezzaOrma() = abs(endLed - startLed)
        s.foot_contact_length_mm = (s.foot_front_mm - s.foot_rear_mm) + cfg_.led_step_mm;
    }

    // Official GaitR IN / OUT filter (Manual p. 156: GaitR=N requires >N consecutive LEDs)
    const int32_t in_thresh = std::max<int32_t>(0, cfg_.gaitr_in_leds) + 1;
    const int32_t out_thresh = std::max<int32_t>(0, cfg_.gaitr_out_leds) + 1;

    bool next_contact = in_contact_;
    if (!initialized_) {
        next_contact = (max_seg_len >= in_thresh);
        in_contact_ = next_contact;
        state_start_ms_ = time_ms;
        cur_foot_strike_ms_ = time_ms;
        initialized_ = true;
    } else if (!in_contact_) {
        if (max_seg_len >= in_thresh) {
            next_contact = true;
        }
    } else {
        if (max_seg_len < out_thresh) {
            next_contact = false;
        }
    }

    uint8_t step_event_pulse = 0;

    if (next_contact && !in_contact_) {
        // Flight -> Contact (Foot Strike)
        const uint64_t flight_ms = (time_ms >= state_start_ms_) ? (time_ms - state_start_ms_) : 0;
        const bool flight_ok =
            (static_cast<int32_t>(flight_ms) >= cfg_.min_flight_time_ms) &&
            (cfg_.max_flight_time_ms <= 0 || static_cast<int32_t>(flight_ms) <= cfg_.max_flight_time_ms);

        cur_contact_has_valid_flight_ = flight_ok;
        cur_contact_flight_s_ = flight_ok ? (static_cast<float>(flight_ms) * 0.001f) : 0.0f;
        if (flight_ok) {
            last_flight_time_s_ = cur_contact_flight_s_;
        }

        in_contact_ = true;
        state_start_ms_ = time_ms;
        cur_foot_strike_ms_ = time_ms;
        has_cur_contact_bounds_ = false;
        has_full_support_len_ = false;
        full_support_len_leds_ = 0;
        has_end_pressione_ = false;
        end_pressione_ms_ = 0;
        has_start_rilascio_ = false;
        start_rilascio_ms_ = 0;
    } else if (!next_contact && in_contact_) {
        // Contact -> Flight (Toe Off): finalize this step record
        const uint64_t contact_ms = (time_ms >= state_start_ms_) ? (time_ms - state_start_ms_) : 0;
        const float foot_len_mm = has_cur_contact_bounds_
                                      ? ((cur_contact_front_mm_ - cur_contact_rear_mm_) + cfg_.led_step_mm)
                                      : 0.0f;
        const bool foot_len_ok = (cfg_.min_foot_length_cm <= 0.0f) || ((foot_len_mm * 0.1f) >= cfg_.min_foot_length_cm);

        if (static_cast<int32_t>(contact_ms) >= cfg_.min_contact_time_ms && foot_len_ok) {
            const float contact_s = static_cast<float>(contact_ms) * 0.001f;
            last_contact_time_s_ = contact_s;

            // Exact official Step Time (Manual p. 186): FootStrike[n] - FootStrike[n-1]
            float step_time_s = 0.0f;
            if (has_prev_foot_strike_ && cur_foot_strike_ms_ > prev_foot_strike_ms_) {
                const uint64_t dt_ms = cur_foot_strike_ms_ - prev_foot_strike_ms_;
                // Guard against huge pauses exceeding max_flight_time + contact
                if (cfg_.max_flight_time_ms <= 0 || cur_contact_has_valid_flight_) {
                    step_time_s = static_cast<float>(dt_ms) * 0.001f;
                }
            }
            if (step_time_s > 0.0f) {
                last_step_time_s_ = step_time_s;
                last_pace_steps_per_s_ = 1.0f / step_time_s;
            }

            // Official sub-phases (OptoJump.Piede::get_ContactPhase / get_FootFlat / get_PropulsivePhase)
            float cp_s = 0.0f;
            float ff_s = 0.0f;
            float pp_s = 0.0f;
            if (has_end_pressione_ && end_pressione_ms_ >= cur_foot_strike_ms_) {
                cp_s = static_cast<float>(end_pressione_ms_ - cur_foot_strike_ms_) * 0.001f;
            }
            if (has_end_pressione_ && has_start_rilascio_ && start_rilascio_ms_ >= end_pressione_ms_) {
                ff_s = static_cast<float>(start_rilascio_ms_ - end_pressione_ms_) * 0.001f;
            }
            if (has_start_rilascio_ && time_ms >= start_rilascio_ms_) {
                pp_s = static_cast<float>(time_ms - start_rilascio_ms_) * 0.001f;
            }
            last_contact_phase_s_ = cp_s;
            last_foot_flat_s_ = ff_s;
            last_propulsive_phase_s_ = pp_s;

            // Official Step Length (Manual pp. 117 & 186, OptoJump.Piedi::CalcolaPasso) — stored in mm for QTM
            float step_mm = 0.0f;
            float stride_mm = 0.0f;
            float speed_ms = 0.0f;
            float accel_ms2 = 0.0f;
            if (has_cur_contact_bounds_ && has_prev_contact_bounds_ && step_time_s > 0.0f) {
                float prev_ref_mm = prev_contact_front_mm_;
                float curr_ref_mm = cur_contact_front_mm_;
                switch (cfg_.step_length_mode) {
                    case StepLengthMode::TipToTip:
                        prev_ref_mm = prev_contact_front_mm_;
                        curr_ref_mm = cur_contact_front_mm_;
                        break;
                    case StepLengthMode::HeelToHeel:
                        prev_ref_mm = prev_contact_rear_mm_;
                        curr_ref_mm = cur_contact_rear_mm_;
                        break;
                    case StepLengthMode::TipToHeel:
                        prev_ref_mm = prev_contact_front_mm_;
                        curr_ref_mm = cur_contact_rear_mm_;
                        break;
                    case StepLengthMode::HeelToTip:
                        prev_ref_mm = prev_contact_rear_mm_;
                        curr_ref_mm = cur_contact_front_mm_;
                        break;
                }

                const float delta_x_mm = curr_ref_mm - prev_ref_mm;
                float step_len_mm = 0.0f;
                if (cfg_.mode == RunMode::Treadmill) {
                    const float speed_mm_per_s = (cfg_.treadmill_speed_kmh / 3.6f) * 1000.0f;
                    step_len_mm = speed_mm_per_s * step_time_s + delta_x_mm;
                } else {
                    step_len_mm = std::fabs(delta_x_mm);
                }

                if (step_len_mm > 0.0f) {
                    step_mm = step_len_mm;
                    if (has_prev_step_length_) {
                        stride_mm = prev_step_length_mm_ + step_mm;
                        last_stride_length_mm_ = stride_mm;
                    }
                    prev_step_length_mm_ = step_mm;
                    has_prev_step_length_ = true;
                    last_step_length_mm_ = step_mm;

                    speed_ms = (step_mm * 0.001f) / step_time_s;
                    if (has_prev_speed_) {
                        accel_ms2 = (speed_ms - prev_speed_m_s_) / step_time_s;
                        last_acceleration_m_s2_ = accel_ms2;
                    }
                    prev_speed_m_s_ = speed_ms;
                    has_prev_speed_ = true;
                    last_speed_m_s_ = speed_ms;
                }
            }

            ++step_counter_;
            step_event_pulse = 1;

            StepRecord rec;
            rec.step_number = step_counter_;
            rec.foot_strike_s = static_cast<double>(cur_foot_strike_ms_) * 0.001;
            rec.toe_off_s = static_cast<double>(time_ms) * 0.001;
            rec.contact_time_s = contact_s;
            rec.flight_time_s = cur_contact_has_valid_flight_ ? cur_contact_flight_s_ : 0.0f;
            rec.step_time_s = step_time_s;
            rec.pace_steps_per_s = (step_time_s > 0.0f) ? (1.0f / step_time_s) : 0.0f;
            rec.step_length_mm = step_mm;
            rec.stride_length_mm = stride_mm;
            rec.speed_m_s = speed_ms;
            rec.acceleration_m_s2 = accel_ms2;
            rec.contact_phase_s = cp_s;
            rec.foot_flat_s = ff_s;
            rec.propulsive_phase_s = pp_s;
            rec.foot_rear_mm = has_cur_contact_bounds_ ? cur_contact_rear_mm_ : 0.0f;
            rec.foot_front_mm = has_cur_contact_bounds_ ? cur_contact_front_mm_ : 0.0f;
            rec.foot_length_mm = foot_len_mm;
            rec.last_sync_time_s = last_sync_time_s_;
            rec.last_sync_sub_ms_us = last_sync_sub_ms_us_;
            completed_steps_.push_back(rec);

            if (has_cur_contact_bounds_) {
                prev_contact_rear_mm_ = cur_contact_rear_mm_;
                prev_contact_front_mm_ = cur_contact_front_mm_;
                has_prev_contact_bounds_ = true;
            }
            prev_foot_strike_ms_ = cur_foot_strike_ms_;
            has_prev_foot_strike_ = true;
        }
        in_contact_ = false;
        state_start_ms_ = time_ms;
    }

    if (in_contact_ && count > 0) {
        // In Treadmill mode, a planted foot rides backward with the belt at v_belt during stance.
        // Express rear/front in belt-referenced coordinates anchored at cur_foot_strike_ms_
        // (matching OptoJump.Piede::SpostaPiede / GetDistanzaPercorsa in OptojumpNext.exe).
        float belt_offset_mm = 0.0f;
        if (cfg_.mode == RunMode::Treadmill && time_ms >= cur_foot_strike_ms_) {
            const float speed_mm_per_ms = cfg_.treadmill_speed_kmh / 3.6f;
            belt_offset_mm = speed_mm_per_ms * static_cast<float>(time_ms - cur_foot_strike_ms_);
        }
        const float strike_rear_mm = s.foot_rear_mm + belt_offset_mm;
        const float strike_front_mm = s.foot_front_mm + belt_offset_mm;

        if (!has_cur_contact_bounds_) {
            cur_contact_rear_mm_ = strike_rear_mm;
            cur_contact_front_mm_ = strike_front_mm;
            has_cur_contact_bounds_ = true;
        } else {
            cur_contact_rear_mm_ = std::min(cur_contact_rear_mm_, strike_rear_mm);
            cur_contact_front_mm_ = std::max(cur_contact_front_mm_, strike_front_mm);
        }

        // Exact OptoJump.Piede::CheckPiede2 sub-phase state machine
        const int32_t tol = std::max<int32_t>(0, cfg_.foot_flat_tol_leds);
        if (!has_full_support_len_ || instant_span_leds > (full_support_len_leds_ + tol)) {
            full_support_len_leds_ = instant_span_leds;
            has_full_support_len_ = true;
            end_pressione_ms_ = time_ms;
            has_end_pressione_ = true;
            has_start_rilascio_ = false;
            start_rilascio_ms_ = 0;
        } else if (instant_span_leds < (full_support_len_leds_ - tol)) {
            if (!has_start_rilascio_) {
                start_rilascio_ms_ = time_ms;
                has_start_rilascio_ = true;
            }
        }
    }

    s.contact_filtered = in_contact_ ? 1u : 0u;

    // Sync channels (one-shot pulse on edge)
    s.input_blue = input_blue_;
    s.input_green = input_green_;
    s.sync_edge = pending_sync_edge_;
    s.sync_sub_ms_us = pending_sync_sub_ms_us_;
    pending_sync_edge_ = 0;

    // Sample-and-hold official Run Data columns
    s.step_event = step_event_pulse;
    s.contact_time_s = last_contact_time_s_;
    s.flight_time_s = last_flight_time_s_;
    s.step_time_s = last_step_time_s_;
    s.pace_steps_per_s = last_pace_steps_per_s_;
    s.step_length_mm = last_step_length_mm_;
    s.stride_length_mm = last_stride_length_mm_;
    s.speed_m_s = last_speed_m_s_;
    s.acceleration_m_s2 = last_acceleration_m_s2_;
    s.contact_phase_s = last_contact_phase_s_;
    s.foot_flat_s = last_foot_flat_s_;
    s.propulsive_phase_s = last_propulsive_phase_s_;
    s.step_counter = step_counter_;

    // Diagnostics
    s.sram_fill_pct = sram_fill_pct_;
    s.dropped_frames = total_dropped_frames_;
    s.low_battery = low_battery_;
    s.battery_supply = battery_supply_;

    return s;
}

std::vector<uint16_t> RunningMetricsEngine::currentlyInterruptedLeds() const {
    std::vector<uint16_t> out;
    for (size_t i = 0; i < led_state_.size(); ++i) {
        if (led_state_[i] != 0) {
            out.push_back(static_cast<uint16_t>(i));
        }
    }
    return out;
}

namespace {

const char* runModeStr(RunMode m) {
    return (m == RunMode::Overground) ? "Overground" : "Treadmill";
}

const char* directionStr(RunDirection d) {
    return (d == RunDirection::InterfaceSide) ? "Interface Side" : "Opposite Side";
}

const char* stepLengthModeStr(StepLengthMode m) {
    switch (m) {
        case StepLengthMode::TipToTip: return "Tip-to-Tip";
        case StepLengthMode::HeelToHeel: return "Heel-to-Heel";
        case StepLengthMode::TipToHeel: return "Tip-to-Heel";
        case StepLengthMode::HeelToTip: return "Heel-to-Tip";
    }
    return "Tip-to-Tip";
}

} // namespace

bool writeStepsTable(const std::string& file_path,
                     const std::vector<StepRecord>& steps,
                     const StepExportMetadata& meta,
                     char delimiter,
                     std::string* error_out) {
    std::ofstream ofs(file_path, std::ios::out | std::ios::trunc);
    if (!ofs.is_open()) {
        if (error_out) {
            *error_out = "Cannot open step table file for writing: " + file_path;
        }
        return false;
    }

    const char d = delimiter;
    ofs << std::fixed;
    ofs << "# Microgate OptoJump Next - Step-by-Step Export (Official Run Data Columns, Manual p. 186)\n";
    ofs << "# Source=" << (meta.source_label.empty() ? "QTM Live Capture" : meta.source_label)
        << ", Serial=" << meta.device_serial
        << ", Bars=" << meta.bars_count
        << ", TotalLEDs=" << meta.config.total_leds
        << ", LedStepMm=" << std::setprecision(2) << meta.config.led_step_mm << "\n";
    ofs << "# Mode=" << runModeStr(meta.config.mode)
        << ", TreadmillSpeedKmh=" << std::setprecision(2) << meta.config.treadmill_speed_kmh
        << ", Direction=" << directionStr(meta.config.direction)
        << ", StepLengthCalculation=" << stepLengthModeStr(meta.config.step_length_mode) << "\n";
    ofs << "# MinContactMs=" << meta.config.min_contact_time_ms
        << ", MinFlightMs=" << meta.config.min_flight_time_ms
        << ", MaxFlightMs=" << meta.config.max_flight_time_ms
        << ", MinFootLengthCm=" << std::setprecision(1) << meta.config.min_foot_length_cm
        << ", FilterGaitRIn=" << meta.config.gaitr_in_leds
        << ", FilterGaitROut=" << meta.config.gaitr_out_leds
        << ", StrobeGlitchFilter=" << (meta.config.reject_ir_strobe_glitches ? "ON" : "OFF")
        << ", StrobeGlitchFramesRejected=" << meta.strobe_glitch_frames_rejected
        << ", MaskedLeds=\"" << meta.masked_leds << "\""
        << ", DroppedFrames=" << meta.dropped_frames << "\n";

    ofs << "Step" << d << "FootStrike (s)" << d << "ToeOff (s)" << d
        << "Contact Time (s)" << d << "Flight Time (s)" << d << "Step Time (s)" << d << "Pace (step/s)" << d
        << "Step Length (mm)" << d << "Stride Length (mm)" << d << "Speed (m/s)" << d << "Acceleration (m/s2)" << d
        << "Contact Phase (s)" << d << "Foot Flat (s)" << d << "Propulsive Phase (s)" << d
        << "Foot Rear (mm)" << d << "Foot Front (mm)" << d << "Foot Length (mm)" << d
        << "Sync Ref (s)" << d << "Sync SubMs Offset (us)\n";

    for (const auto& r : steps) {
        ofs << r.step_number << d
            << std::setprecision(3) << r.foot_strike_s << d
            << std::setprecision(3) << r.toe_off_s << d
            << std::setprecision(3) << r.contact_time_s << d
            << std::setprecision(3) << r.flight_time_s << d
            << std::setprecision(3) << r.step_time_s << d
            << std::setprecision(3) << r.pace_steps_per_s << d
            << std::setprecision(1) << r.step_length_mm << d
            << std::setprecision(1) << r.stride_length_mm << d
            << std::setprecision(3) << r.speed_m_s << d
            << std::setprecision(3) << r.acceleration_m_s2 << d
            << std::setprecision(3) << r.contact_phase_s << d
            << std::setprecision(3) << r.foot_flat_s << d
            << std::setprecision(3) << r.propulsive_phase_s << d
            << std::setprecision(1) << r.foot_rear_mm << d
            << std::setprecision(1) << r.foot_front_mm << d
            << std::setprecision(1) << r.foot_length_mm << d
            << std::setprecision(3) << r.last_sync_time_s << d
            << std::setprecision(1) << r.last_sync_sub_ms_us << "\n";
    }

    if (!ofs.good()) {
        if (error_out) {
            *error_out = "Error writing step table file: " + file_path;
        }
        return false;
    }
    return true;
}

} // namespace qdevice_optojump
