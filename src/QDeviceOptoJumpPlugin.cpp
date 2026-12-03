#include "qdevice_optojump/OptoJumpFtdiClient.hpp"
#include "qdevice_optojump/OptoJumpSampleBuffer.hpp"

#include <qualisys/qdevice-api/qdevice_api.h>
#include <qualisys/qdevice-api/qdevice_utilities.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

namespace {

using namespace qdevice_optojump;

constexpr const char* INTEGRATION_NAME    = "Microgate OptoJump Next";
constexpr const char* INTEGRATION_DESC    = "USB FTDI 1000 Hz integration for Microgate OptoJump Next (raw RLE LEDs + official Run Data columns + 62.5 us trigger sync + automatic step-by-step CSV export)";
constexpr const char* INTEGRATION_URL     = "https://microgate.it/en/products/optojump-next/";
constexpr const char* INTEGRATION_VERSION = "1.0.1";
constexpr float kSampleRateHz             = 1000.0f;

struct ChannelProfileFlags {
    bool raw_masks = true;
    bool processed_run = true;
    bool diagnostics = true;
};

ChannelProfileFlags profileToFlags(const std::string& profile) {
    if (profile == "Running Essentials") {
        return {false, true, false};
    }
    if (profile == "Raw Only") {
        return {true, false, true};
    }
    // Default: "Full (Raw + Run + Diag)"
    return {true, true, true};
}

struct ManagedOptoJump {
    DiscoveredOptoJumpDevice info;
    std::unique_ptr<OptoJumpFtdiClient> client;
    std::unique_ptr<OptoJumpSampleBuffer> buffer;
    uint64_t next_sample_number = 0;
};

struct PluginState {
    std::mutex mutex;
    qd_state state = qd_state_disconnected;

    // Configurable properties (strictly official OptoJump Next Running/Treadmill parameters + ergonomic export/profile)
    std::string mode = "Treadmill";
    std::string direction = "Opposite Side";
    std::string step_length_mode = "Tip-to-Tip";
    float treadmill_speed_kmh = 10.0f;
    int32_t min_contact_time_ms = 20;
    int32_t min_flight_time_ms = 20;
    int32_t max_flight_time_ms = 2000;
    float min_foot_length_cm = 0.0f;
    int32_t gaitr_in_leds = 0;
    int32_t gaitr_out_leds = 0;
    int32_t foot_flat_tol_leds = 1;
    bool reject_ir_strobe_glitches = true;
    std::string sync_mode = "USB Software";
    std::string channel_profile = "Full (Raw + Run + Diag)";
    std::string masked_led_ranges;
    std::string step_export_mode = "Auto (QTM Data Dir)";
    std::string step_export_dir; // Custom directory when Step Export Mode == "Custom Dir"

    // Active snapshot while connected
    ChannelProfileFlags active_flags{};

    std::vector<DiscoveredOptoJumpDevice> discovered;
    std::vector<ManagedOptoJump> connected;
    bool pending_final_flush = false;
};

PluginState& getState() {
    static PluginState s;
    return s;
}

qd_call_status okStatus() {
    return {qd_call_status_type_ok, nullptr};
}

qd_call_status errorStatus(const std::string& msg) {
    thread_local std::string tl_err;
    tl_err = msg;
    return {qd_call_status_type_error, tl_err.c_str()};
}

qd_static_chars makeStaticChars(const char* str) {
    return {str, std::strlen(str)};
}

std::string formatFloat(float v) {
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%.2f", v);
    return std::string(buf);
}

std::string currentTimestampCompact() {
    const auto now = std::chrono::system_clock::now();
    const std::time_t tt = std::chrono::system_clock::to_time_t(now);
    std::tm tm_local{};
#ifdef _WIN32
    localtime_s(&tm_local, &tt);
#else
    localtime_r(&tt, &tm_local);
#endif
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%04d%02d%02d_%02d%02d%02d",
                  tm_local.tm_year + 1900, tm_local.tm_mon + 1, tm_local.tm_mday,
                  tm_local.tm_hour, tm_local.tm_min, tm_local.tm_sec);
    return std::string(buf);
}

RunningConfig buildRunningConfig(const PluginState& st, const DiscoveredOptoJumpDevice& dev) {
    RunningConfig cfg;
    cfg.mode = (st.mode == "Overground") ? RunMode::Overground : RunMode::Treadmill;
    cfg.direction = (st.direction == "Interface Side") ? RunDirection::InterfaceSide : RunDirection::OppositeSide;
    if (st.step_length_mode == "Heel-to-Heel") cfg.step_length_mode = StepLengthMode::HeelToHeel;
    else if (st.step_length_mode == "Tip-to-Heel") cfg.step_length_mode = StepLengthMode::TipToHeel;
    else if (st.step_length_mode == "Heel-to-Tip") cfg.step_length_mode = StepLengthMode::HeelToTip;
    else cfg.step_length_mode = StepLengthMode::TipToTip;

    cfg.treadmill_speed_kmh = st.treadmill_speed_kmh;
    cfg.min_contact_time_ms = st.min_contact_time_ms;
    cfg.min_flight_time_ms = st.min_flight_time_ms;
    cfg.max_flight_time_ms = st.max_flight_time_ms;
    cfg.min_foot_length_cm = st.min_foot_length_cm;
    cfg.gaitr_in_leds = st.gaitr_in_leds;
    cfg.gaitr_out_leds = st.gaitr_out_leds;
    cfg.foot_flat_tol_leds = st.foot_flat_tol_leds;
    cfg.reject_ir_strobe_glitches = st.reject_ir_strobe_glitches;

    if (st.sync_mode == "Jack Green NO") cfg.sync_mode = SyncMode::JackGreenNO;
    else if (st.sync_mode == "Jack Blue NC") cfg.sync_mode = SyncMode::JackBlueNC;
    else cfg.sync_mode = SyncMode::UsbSoftware;

    cfg.total_leds = dev.totalLeds();
    cfg.led_step_mm = dev.ledStepMm();
    return cfg;
}

void parseGlobalProperties(const qd_properties& props, PluginState& st) {
    QDevice::Utilities::try_assign_property_value("Mode", props, st.mode);
    QDevice::Utilities::try_assign_property_value("Direction", props, st.direction);
    QDevice::Utilities::try_assign_property_value("Step Length Calculation", props, st.step_length_mode);
    QDevice::Utilities::try_assign_property_value("Treadmill Speed Kmh", props, st.treadmill_speed_kmh);
    QDevice::Utilities::try_assign_property_value("Min Contact Time Ms", props, st.min_contact_time_ms);
    QDevice::Utilities::try_assign_property_value("Min Flight Time Ms", props, st.min_flight_time_ms);
    QDevice::Utilities::try_assign_property_value("Max Flight Time Ms", props, st.max_flight_time_ms);
    QDevice::Utilities::try_assign_property_value("Min Foot Length Cm", props, st.min_foot_length_cm);
    QDevice::Utilities::try_assign_property_value("Filter GaitR In Leds", props, st.gaitr_in_leds);
    QDevice::Utilities::try_assign_property_value("Filter GaitR Out Leds", props, st.gaitr_out_leds);
    QDevice::Utilities::try_assign_property_value("Foot Flat Tol Leds", props, st.foot_flat_tol_leds);
    QDevice::Utilities::try_assign_property_value("Reject IR Strobe Glitches", props, st.reject_ir_strobe_glitches);
    QDevice::Utilities::try_assign_property_value("Sync Mode", props, st.sync_mode);
    QDevice::Utilities::try_assign_property_value("Channel Profile", props, st.channel_profile);
    QDevice::Utilities::try_assign_property_value("Masked Led Ranges", props, st.masked_led_ranges);
    QDevice::Utilities::try_assign_property_value("Step Export Mode", props, st.step_export_mode);
    QDevice::Utilities::try_assign_property_value("Step Export Dir", props, st.step_export_dir);
}

void populateDeviceDescriptor(qd_device& dst,
                              const DiscoveredOptoJumpDevice& dev,
                              const ChannelProfileFlags& flags) {
    dst.category = qd_device_category_generic;
    dst.serial_number = create_chars(dev.serial_number.empty() ? "OptoJump-USB" : dev.serial_number);

    // 11 core raw/sync channels + optional 6 raw masks + optional 13 official run columns + optional 4 diagnostics
    const size_t ch_count = 11
        + (flags.raw_masks ? 6 : 0)
        + (flags.processed_run ? 13 : 0)
        + (flags.diagnostics ? 4 : 0);

    dst.channels = create_channels(ch_count);
    size_t c = 0;

    // Core 1000 Hz LED + Trigger Sync channels
    dst.channels.data[c++] = QDevice::Utilities::create_channel("Contact", qd_sample_encoding_bool8, qd_channel_unit_none, kSampleRateHz);
    dst.channels.data[c++] = QDevice::Utilities::create_channel("Contact Filtered", qd_sample_encoding_bool8, qd_channel_unit_none, kSampleRateHz);
    dst.channels.data[c++] = QDevice::Utilities::create_channel("Interrupted Led Count", qd_sample_encoding_int32, qd_channel_unit_none, kSampleRateHz);
    dst.channels.data[c++] = QDevice::Utilities::create_channel("Active Segments", qd_sample_encoding_int32, qd_channel_unit_none, kSampleRateHz);
    dst.channels.data[c++] = QDevice::Utilities::create_channel("Foot Rear Pos", qd_sample_encoding_float32, qd_channel_unit_millimeters, kSampleRateHz);
    dst.channels.data[c++] = QDevice::Utilities::create_channel("Foot Front Pos", qd_sample_encoding_float32, qd_channel_unit_millimeters, kSampleRateHz);
    dst.channels.data[c++] = QDevice::Utilities::create_channel("Foot Contact Length", qd_sample_encoding_float32, qd_channel_unit_millimeters, kSampleRateHz);
    dst.channels.data[c++] = QDevice::Utilities::create_channel("Input Blue", qd_sample_encoding_bool8, qd_channel_unit_none, kSampleRateHz);
    dst.channels.data[c++] = QDevice::Utilities::create_channel("Input Green", qd_sample_encoding_bool8, qd_channel_unit_none, kSampleRateHz);
    dst.channels.data[c++] = QDevice::Utilities::create_channel("Sync Edge", qd_sample_encoding_bool8, qd_channel_unit_none, kSampleRateHz);
    dst.channels.data[c++] = QDevice::Utilities::create_channel("Sync SubMs Offset (us)", qd_sample_encoding_float32, qd_channel_unit_none, kSampleRateHz);

    if (flags.raw_masks) {
        for (int w = 0; w < 6; ++w) {
            char name[32];
            std::snprintf(name, sizeof(name), "Raw Led Mask %d-%d", w * 32, w * 32 + 31);
            dst.channels.data[c++] = QDevice::Utilities::create_channel(name, qd_sample_encoding_int32, qd_channel_unit_none, kSampleRateHz);
        }
    }

    if (flags.processed_run) {
        // Strictly official OptoJump Next Run Data Columns (Manual p. 186, purely spatiotemporal, spatial in mm)
        dst.channels.data[c++] = QDevice::Utilities::create_channel("Step Event", qd_sample_encoding_bool8, qd_channel_unit_none, kSampleRateHz);
        dst.channels.data[c++] = QDevice::Utilities::create_channel("Contact Time (s)", qd_sample_encoding_float32, qd_channel_unit_none, kSampleRateHz);
        dst.channels.data[c++] = QDevice::Utilities::create_channel("Flight Time (s)", qd_sample_encoding_float32, qd_channel_unit_none, kSampleRateHz);
        dst.channels.data[c++] = QDevice::Utilities::create_channel("Step Time (s)", qd_sample_encoding_float32, qd_channel_unit_none, kSampleRateHz);
        dst.channels.data[c++] = QDevice::Utilities::create_channel("Pace (step/s)", qd_sample_encoding_float32, qd_channel_unit_none, kSampleRateHz);
        dst.channels.data[c++] = QDevice::Utilities::create_channel("Step Length", qd_sample_encoding_float32, qd_channel_unit_millimeters, kSampleRateHz);
        dst.channels.data[c++] = QDevice::Utilities::create_channel("Stride Length", qd_sample_encoding_float32, qd_channel_unit_millimeters, kSampleRateHz);
        dst.channels.data[c++] = QDevice::Utilities::create_channel("Speed", qd_sample_encoding_float32, qd_channel_unit_meters_per_second, kSampleRateHz);
        dst.channels.data[c++] = QDevice::Utilities::create_channel("Acceleration (m/s2)", qd_sample_encoding_float32, qd_channel_unit_none, kSampleRateHz);
        dst.channels.data[c++] = QDevice::Utilities::create_channel("Contact Phase (s)", qd_sample_encoding_float32, qd_channel_unit_none, kSampleRateHz);
        dst.channels.data[c++] = QDevice::Utilities::create_channel("Foot Flat (s)", qd_sample_encoding_float32, qd_channel_unit_none, kSampleRateHz);
        dst.channels.data[c++] = QDevice::Utilities::create_channel("Propulsive Phase (s)", qd_sample_encoding_float32, qd_channel_unit_none, kSampleRateHz);
        dst.channels.data[c++] = QDevice::Utilities::create_channel("Step Counter", qd_sample_encoding_int32, qd_channel_unit_none, kSampleRateHz);
    }

    if (flags.diagnostics) {
        dst.channels.data[c++] = QDevice::Utilities::create_channel("SRAM Fill (%)", qd_sample_encoding_float32, qd_channel_unit_none, kSampleRateHz);
        dst.channels.data[c++] = QDevice::Utilities::create_channel("Dropped Frames", qd_sample_encoding_int32, qd_channel_unit_none, kSampleRateHz);
        dst.channels.data[c++] = QDevice::Utilities::create_channel("Low Battery", qd_sample_encoding_bool8, qd_channel_unit_none, kSampleRateHz);
        dst.channels.data[c++] = QDevice::Utilities::create_channel("Battery Supply", qd_sample_encoding_bool8, qd_channel_unit_none, kSampleRateHz);
    }

    // Read-only hardware metadata properties
    dst.properties = create_properties(5);
    const std::string bars_str = std::to_string(dev.num_rx_devices > 0 ? dev.num_rx_devices : dev.bars_x);
    const std::string leds_str = std::to_string(dev.totalLeds());
    const std::string res_str = formatFloat(dev.ledStepMm());
    const std::string fw_str = dev.fw_pic.empty() ? "Unknown" : ("PIC " + dev.fw_pic + " / Logic " + dev.fw_logic);
    const std::string type_str = (dev.interface_type == OJBarType::OptoGait) ? "OptoGait" : "OptoJump";

    dst.properties.data[0] = QDevice::Utilities::create_property("Bars Count", true, qd_property_type_int32, bars_str, bars_str, "");
    dst.properties.data[1] = QDevice::Utilities::create_property("Total Leds", true, qd_property_type_int32, leds_str, leds_str, "");
    dst.properties.data[2] = QDevice::Utilities::create_property("Resolution Mm", true, qd_property_type_float32, res_str, res_str, "");
    dst.properties.data[3] = QDevice::Utilities::create_property("Firmware", true, qd_property_type_string_utf8, fw_str, fw_str, "");
    dst.properties.data[4] = QDevice::Utilities::create_property("Interface Type", true, qd_property_type_string_utf8, type_str, type_str, "");
}

qd_call_status QD_STDCALL actionLocateBars(const struct qd_configuration* config) {
    auto& st = getState();
    std::lock_guard<std::mutex> lk(st.mutex);
    if (config) {
        parseGlobalProperties(config->properties, st);
    }
    std::string err;
    auto found = OptoJumpFtdiClient::discoverDevices(&err);
    if (found.empty() && !err.empty()) {
        return errorStatus(err);
    }
    st.discovered = std::move(found);
    return okStatus();
}

qd_call_status QD_STDCALL actionAutoMaskBlockedLeds(const struct qd_configuration* config) {
    auto& st = getState();
    std::lock_guard<std::mutex> lk(st.mutex);
    if (config) {
        parseGlobalProperties(config->properties, st);
    }
    if (st.state != qd_state_connected || st.connected.empty()) {
        return errorStatus("Connect to OptoJump bars before running Auto-Mask Blocked LEDs.");
    }
    auto& dev = st.connected[0];
    std::string err;
    if (!dev.client->startAcquisition(&err)) {
        return errorStatus(err);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(250));
    dev.client->stopAcquisition(&err);

    const auto blocked = dev.buffer->currentlyInterruptedLeds();
    LedFilter filter;
    filter.parseString(st.masked_led_ranges);
    for (uint16_t led : blocked) {
        if (!filter.isMasked(led)) {
            filter.addRange(led, led);
        }
    }
    st.masked_led_ranges = filter.toString();
    dev.buffer->configure(buildRunningConfig(st, dev.info), filter);
    return okStatus();
}

std::filesystem::path resolveQtmDataDirectory() {
    std::error_code ec;
    const auto cwd = std::filesystem::current_path(ec);

    // 1) If QTM's working directory is an active QTM project root containing Settings.qtmproj + Data/
    if (!ec && !cwd.empty()) {
        if (std::filesystem::exists(cwd / "Settings.qtmproj", ec) &&
            std::filesystem::is_directory(cwd / "Data", ec)) {
            return cwd / "Data";
        }
    }

#ifdef _WIN32
    // 2) Query HKCU\Software\Qualisys\QTM\Settings\Directories -> "Measurement files"
    wchar_t buf[MAX_PATH * 2] = {};
    DWORD buf_bytes = sizeof(buf);
    const LSTATUS status = RegGetValueW(
        HKEY_CURRENT_USER,
        L"Software\\Qualisys\\QTM\\Settings\\Directories",
        L"Measurement files",
        RRF_RT_REG_SZ,
        nullptr,
        buf,
        &buf_bytes);
    if (status == ERROR_SUCCESS && buf[0] != L'\0') {
        std::filesystem::path reg_dir(buf);
        if (reg_dir.is_relative() && !cwd.empty()) {
            reg_dir = cwd / reg_dir;
        }
        return reg_dir;
    }
#endif

    // 3) Fallback to cwd/Data if present
    if (!ec && !cwd.empty() && std::filesystem::is_directory(cwd / "Data", ec)) {
        return cwd / "Data";
    }
    return {};
}

void tryAutoExportStepTsv(const PluginState& st, const ManagedOptoJump& dev) {
    if (st.step_export_mode == "Disabled" || !dev.buffer) {
        return;
    }
    const auto steps = dev.buffer->completedStepsSnapshot();
    if (steps.empty()) {
        return;
    }
    try {
        std::filesystem::path dir;
        if (st.step_export_mode == "Custom Dir" || !st.step_export_dir.empty()) {
            if (!st.step_export_dir.empty()) {
                dir = std::filesystem::path(st.step_export_dir);
            } else {
                dir = resolveQtmDataDirectory();
            }
        } else {
            dir = resolveQtmDataDirectory();
        }
        if (dir.empty()) {
            return;
        }

        std::error_code ec;
        std::filesystem::create_directories(dir, ec);
        if (ec) {
            return;
        }
        const std::string serial = dev.info.serial_number.empty() ? "OptoJump" : dev.info.serial_number;
        const std::string fname = "optojump_steps_" + serial + "_" + currentTimestampCompact() + ".tsv";
        const std::filesystem::path full_path = dir / fname;

        StepExportMetadata meta;
        meta.device_serial = serial;
        meta.bars_count = static_cast<int>(dev.info.num_rx_devices > 0 ? dev.info.num_rx_devices : dev.info.bars_x);
        meta.config = buildRunningConfig(st, dev.info);
        meta.masked_leds = st.masked_led_ranges;
        meta.dropped_frames = static_cast<int32_t>(dev.buffer->totalDroppedFrames());
        meta.strobe_glitch_frames_rejected = dev.buffer->strobeGlitchFramesRejected();
        meta.source_label = "QTM Live Capture";
        writeStepsTsv(full_path.string(), steps, meta, nullptr);
    } catch (...) {
        // Never disrupt QTM stop_streaming on filesystem errors
    }
}

} // namespace

extern "C" {

QD_API struct qd_call_status QD_STDCALL qd_get_integration_version(struct qd_static_chars* version) {
    if (!version) return errorStatus("Null version pointer");
    *version = makeStaticChars(INTEGRATION_VERSION);
    return okStatus();
}

QD_API struct qd_call_status QD_STDCALL qd_get_name(struct qd_static_chars* name) {
    if (!name) return errorStatus("Null name pointer");
    *name = makeStaticChars(INTEGRATION_NAME);
    return okStatus();
}

QD_API struct qd_call_status QD_STDCALL qd_get_description(struct qd_static_chars* desc) {
    if (!desc) return errorStatus("Null description pointer");
    *desc = makeStaticChars(INTEGRATION_DESC);
    return okStatus();
}

QD_API struct qd_call_status QD_STDCALL qd_get_manufacturer_url(struct qd_static_chars* url) {
    if (!url) return errorStatus("Null url pointer");
    *url = makeStaticChars(INTEGRATION_URL);
    return okStatus();
}

QD_API struct qd_call_status QD_STDCALL qd_get_contracts(struct qd_contracts* contracts) {
    if (!contracts) return errorStatus("Null contracts pointer");
    contracts->contracts = nullptr;
    contracts->size = 0;
    return okStatus();
}

QD_API struct qd_call_status QD_STDCALL qd_get_category(qd_device_category* category) {
    if (!category) return errorStatus("Null category pointer");
    *category = qd_device_category_generic;
    return okStatus();
}

QD_API struct qd_call_status QD_STDCALL qd_initialize() {
    auto& st = getState();
    std::lock_guard<std::mutex> lk(st.mutex);
    st.connected.clear();
    st.discovered.clear();
    st.state = qd_state_disconnected;
    st.pending_final_flush = false;
    return okStatus();
}

QD_API struct qd_call_status QD_STDCALL qd_deinitialize() {
    auto& st = getState();
    std::lock_guard<std::mutex> lk(st.mutex);
    for (auto& d : st.connected) {
        if (d.client) d.client->disconnect();
    }
    st.connected.clear();
    st.discovered.clear();
    st.state = qd_state_disconnected;
    st.pending_final_flush = false;
    return okStatus();
}

QD_API struct qd_call_status QD_STDCALL qd_get_actions(struct qd_actions* actions) {
    if (!actions) return errorStatus("Null actions pointer");
    static const qd_action kActions[] = {
        {makeStaticChars("Locate Bars"), &actionLocateBars},
        {makeStaticChars("Auto-Mask Blocked LEDs"), &actionAutoMaskBlockedLeds},
    };
    actions->data = kActions;
    actions->size = sizeof(kActions) / sizeof(kActions[0]);
    return okStatus();
}

QD_API struct qd_call_status QD_STDCALL qd_get_configuration(struct qd_configuration* configuration) {
    if (!configuration) return errorStatus("Null configuration pointer");
    auto& st = getState();
    std::lock_guard<std::mutex> lk(st.mutex);

    configuration->properties = create_properties(17);
    size_t p = 0;
    configuration->properties.data[p++] = QDevice::Utilities::create_property(
        "Mode", false, qd_property_type_string_utf8, st.mode, "Treadmill", "Treadmill, Overground");
    configuration->properties.data[p++] = QDevice::Utilities::create_property(
        "Direction", false, qd_property_type_string_utf8, st.direction, "Opposite Side", "Opposite Side, Interface Side");
    configuration->properties.data[p++] = QDevice::Utilities::create_property(
        "Step Length Calculation", false, qd_property_type_string_utf8, st.step_length_mode, "Tip-to-Tip",
        "Tip-to-Tip, Heel-to-Heel, Tip-to-Heel, Heel-to-Tip");
    configuration->properties.data[p++] = QDevice::Utilities::create_property(
        "Treadmill Speed Kmh", false, qd_property_type_float32, formatFloat(st.treadmill_speed_kmh), "10.00", ">= 0.1, <= 50");
    configuration->properties.data[p++] = QDevice::Utilities::create_property(
        "Min Contact Time Ms", false, qd_property_type_int32, std::to_string(st.min_contact_time_ms), "20", ">= 0, <= 500");
    configuration->properties.data[p++] = QDevice::Utilities::create_property(
        "Min Flight Time Ms", false, qd_property_type_int32, std::to_string(st.min_flight_time_ms), "20", ">= 0, <= 500");
    configuration->properties.data[p++] = QDevice::Utilities::create_property(
        "Max Flight Time Ms", false, qd_property_type_int32, std::to_string(st.max_flight_time_ms), "2000", ">= 0, <= 10000");
    configuration->properties.data[p++] = QDevice::Utilities::create_property(
        "Min Foot Length Cm", false, qd_property_type_float32, formatFloat(st.min_foot_length_cm), "0.00", ">= 0, <= 50");
    configuration->properties.data[p++] = QDevice::Utilities::create_property(
        "Filter GaitR In Leds", false, qd_property_type_int32, std::to_string(st.gaitr_in_leds), "0", ">= 0, <= 10");
    configuration->properties.data[p++] = QDevice::Utilities::create_property(
        "Filter GaitR Out Leds", false, qd_property_type_int32, std::to_string(st.gaitr_out_leds), "0", ">= 0, <= 10");
    configuration->properties.data[p++] = QDevice::Utilities::create_property(
        "Foot Flat Tol Leds", false, qd_property_type_int32, std::to_string(st.foot_flat_tol_leds), "1", ">= 0, <= 10");
    configuration->properties.data[p++] = QDevice::Utilities::create_property(
        "Reject IR Strobe Glitches", false, qd_property_type_boolean,
        st.reject_ir_strobe_glitches ? "true" : "false", "true", "");
    configuration->properties.data[p++] = QDevice::Utilities::create_property(
        "Sync Mode", false, qd_property_type_string_utf8, st.sync_mode, "USB Software", "USB Software, Jack Green NO, Jack Blue NC");
    configuration->properties.data[p++] = QDevice::Utilities::create_property(
        "Channel Profile", false, qd_property_type_string_utf8, st.channel_profile, "Full (Raw + Run + Diag)",
        "Full (Raw + Run + Diag), Running Essentials, Raw Only");
    configuration->properties.data[p++] = QDevice::Utilities::create_property(
        "Masked Led Ranges", false, qd_property_type_string_utf8, st.masked_led_ranges, "", "");
    configuration->properties.data[p++] = QDevice::Utilities::create_property(
        "Step Export Mode", false, qd_property_type_string_utf8, st.step_export_mode, "Auto (QTM Data Dir)",
        "Auto (QTM Data Dir), Custom Dir, Disabled");
    configuration->properties.data[p++] = QDevice::Utilities::create_property(
        "Step Export Dir", false, qd_property_type_string_utf8, st.step_export_dir, "", "");

    const bool is_connected = (st.state != qd_state_disconnected);
    const ChannelProfileFlags flags = is_connected ? st.active_flags : profileToFlags(st.channel_profile);

    if (is_connected) {
        configuration->devices = create_devices(st.connected.size());
        for (size_t i = 0; i < st.connected.size(); ++i) {
            populateDeviceDescriptor(configuration->devices.data[i], st.connected[i].info, flags);
        }
    } else {
        configuration->devices = create_devices(st.discovered.size());
        for (size_t i = 0; i < st.discovered.size(); ++i) {
            populateDeviceDescriptor(configuration->devices.data[i], st.discovered[i], flags);
        }
    }
    return okStatus();
}

QD_API struct qd_call_status QD_STDCALL qd_free_configuration(struct qd_configuration* configuration) {
    if (!configuration) return errorStatus("Null configuration pointer");
    QDevice::Utilities::free_configuration(*configuration);
    return okStatus();
}

QD_API struct qd_call_status QD_STDCALL qd_connect(const struct qd_configuration* configuration) {
    auto& st = getState();
    std::lock_guard<std::mutex> lk(st.mutex);

    if (st.state != qd_state_disconnected) {
        return errorStatus("OptoJump Next is already connected.");
    }
    if (configuration) {
        parseGlobalProperties(configuration->properties, st);
    }

    LedFilter filter;
    if (!filter.parseString(st.masked_led_ranges)) {
        return errorStatus("Invalid Masked Led Ranges syntax. Use e.g. '66-68, 142'.");
    }

    std::string err;
    if (!OptoJumpFtdiClient::isFtdiDriverAvailable(&err)) {
        return errorStatus(err);
    }

    std::vector<DiscoveredOptoJumpDevice> targets = OptoJumpFtdiClient::discoverDevices(&err);
    if (targets.empty()) {
        return errorStatus(err.empty() ? "No Microgate OptoJump Next USB bars found." : err);
    }

    if (configuration && configuration->devices.size > 0) {
        std::vector<DiscoveredOptoJumpDevice> filtered;
        for (size_t i = 0; i < configuration->devices.size; ++i) {
            const auto& req = configuration->devices.data[i];
            if (req.serial_number.data && req.serial_number.size > 0) {
                const std::string want(req.serial_number.data, req.serial_number.size);
                for (const auto& t : targets) {
                    if (t.serial_number == want) {
                        filtered.push_back(t);
                        break;
                    }
                }
            }
        }
        if (!filtered.empty()) {
            targets = std::move(filtered);
        }
    }

    st.connected.clear();
    for (auto& devInfo : targets) {
        ManagedOptoJump m;
        m.client = std::make_unique<OptoJumpFtdiClient>();
        m.buffer = std::make_unique<OptoJumpSampleBuffer>();

        if (!m.client->connect(devInfo.serial_number, &err)) {
            st.connected.clear();
            return errorStatus("Failed to connect to OptoJump '" + devInfo.serial_number + "': " + err);
        }
        if (!m.client->requestSystemConfig(700, &err)) {
            m.client->disconnect();
            st.connected.clear();
            return errorStatus("OptoJump '" + devInfo.serial_number + "' did not respond to GET_SYSTEM_CONF: " + err);
        }

        m.info = m.client->deviceInfo();
        m.info.description = devInfo.description;
        m.info.vid_pid = devInfo.vid_pid;

        m.buffer->configure(buildRunningConfig(st, m.info), filter);
        auto* buf_ptr = m.buffer.get();
        m.client->setFrameCallback([buf_ptr](const FrameDelivery& del) {
            buf_ptr->pushHardwareFrame(del);
        });

        st.connected.push_back(std::move(m));
    }

    st.discovered.clear();
    for (const auto& m : st.connected) {
        st.discovered.push_back(m.info);
    }
    st.active_flags = profileToFlags(st.channel_profile);
    st.pending_final_flush = false;
    st.state = qd_state_connected;
    return okStatus();
}

QD_API struct qd_call_status QD_STDCALL qd_disconnect() {
    auto& st = getState();
    std::lock_guard<std::mutex> lk(st.mutex);
    if (st.state == qd_state_disconnected) {
        return errorStatus("OptoJump Next is already disconnected.");
    }
    for (auto& d : st.connected) {
        if (d.buffer) d.buffer->stop();
        if (d.client) d.client->disconnect();
    }
    st.connected.clear();
    st.pending_final_flush = false;
    st.state = qd_state_disconnected;
    return okStatus();
}

QD_API struct qd_call_status QD_STDCALL qd_start_streaming() {
    auto& st = getState();
    std::lock_guard<std::mutex> lk(st.mutex);
    if (st.state != qd_state_connected) {
        return errorStatus("OptoJump Next must be connected before starting streaming.");
    }

    const auto now = std::chrono::steady_clock::now();
    std::string err;
    for (auto& d : st.connected) {
        d.next_sample_number = 0;
        d.buffer->start(now);
        if (!d.client->startAcquisition(&err)) {
            for (auto& d2 : st.connected) {
                d2.buffer->stop();
                d2.client->stopAcquisition();
            }
            return errorStatus("Failed to start OptoJump acquisition: " + err);
        }
    }
    st.pending_final_flush = false;
    st.state = qd_state_streaming;
    return okStatus();
}

QD_API struct qd_call_status QD_STDCALL qd_stop_streaming() {
    auto& st = getState();
    std::lock_guard<std::mutex> lk(st.mutex);
    if (st.state != qd_state_streaming) {
        return errorStatus("OptoJump Next is not streaming.");
    }
    std::string err;
    for (auto& d : st.connected) {
        d.client->stopAcquisition(&err);
        d.buffer->stop();
        tryAutoExportStepTsv(st, d);
    }
    st.pending_final_flush = true;
    st.state = qd_state_connected;
    return okStatus();
}

QD_API struct qd_call_status QD_STDCALL qd_get_state(qd_state* state) {
    if (!state) return errorStatus("Null state pointer");
    auto& st = getState();
    std::lock_guard<std::mutex> lk(st.mutex);
    *state = st.state;
    return okStatus();
}

QD_API struct qd_call_status QD_STDCALL qd_read_samples(qd_sample_push_fn callback) {
    if (!callback) return errorStatus("Null callback pointer");
    auto& st = getState();
    std::lock_guard<std::mutex> lk(st.mutex);

    if (st.state != qd_state_streaming && !st.pending_final_flush) {
        return okStatus();
    }

    const bool flush_all = st.pending_final_flush;
    const auto now = std::chrono::steady_clock::now();

    for (auto& d : st.connected) {
        std::vector<OptoJumpSample> samples;
        if (!d.buffer->drainSamples(now, flush_all, samples)) {
            st.state = qd_state_connected;
            return errorStatus("OptoJump sample buffer overflowed (>15s unread).");
        }
        if (samples.empty()) {
            continue;
        }

        const size_t n = samples.size();
        const uint64_t start_num = d.next_sample_number;
        d.next_sample_number += n;
        const char* dev_name = d.info.serial_number.c_str();

        auto pushBool = [&](const char* ch, auto getter) {
            std::vector<uint8_t> buf(n);
            for (size_t i = 0; i < n; ++i) buf[i] = getter(samples[i]);
            callback(dev_name, ch, {start_num, qd_sample_encoding_bool8, buf.data(), n});
        };
        auto pushInt = [&](const char* ch, auto getter) {
            std::vector<int32_t> buf(n);
            for (size_t i = 0; i < n; ++i) buf[i] = getter(samples[i]);
            callback(dev_name, ch, {start_num, qd_sample_encoding_int32, reinterpret_cast<uint8_t*>(buf.data()), n});
        };
        auto pushFloat = [&](const char* ch, auto getter) {
            std::vector<float> buf(n);
            for (size_t i = 0; i < n; ++i) buf[i] = getter(samples[i]);
            callback(dev_name, ch, {start_num, qd_sample_encoding_float32, reinterpret_cast<uint8_t*>(buf.data()), n});
        };

        pushBool("Contact", [](const OptoJumpSample& s) { return s.contact; });
        pushBool("Contact Filtered", [](const OptoJumpSample& s) { return s.contact_filtered; });
        pushInt("Interrupted Led Count", [](const OptoJumpSample& s) { return s.interrupted_led_count; });
        pushInt("Active Segments", [](const OptoJumpSample& s) { return s.active_segments; });
        pushFloat("Foot Rear Pos", [](const OptoJumpSample& s) { return s.foot_rear_mm; });
        pushFloat("Foot Front Pos", [](const OptoJumpSample& s) { return s.foot_front_mm; });
        pushFloat("Foot Contact Length", [](const OptoJumpSample& s) { return s.foot_contact_length_mm; });
        pushBool("Input Blue", [](const OptoJumpSample& s) { return s.input_blue; });
        pushBool("Input Green", [](const OptoJumpSample& s) { return s.input_green; });
        pushBool("Sync Edge", [](const OptoJumpSample& s) { return s.sync_edge; });
        pushFloat("Sync SubMs Offset (us)", [](const OptoJumpSample& s) { return s.sync_sub_ms_us; });

        if (st.active_flags.raw_masks) {
            for (int w = 0; w < 6; ++w) {
                char name[32];
                std::snprintf(name, sizeof(name), "Raw Led Mask %d-%d", w * 32, w * 32 + 31);
                pushInt(name, [w](const OptoJumpSample& s) { return s.raw_led_mask[w]; });
            }
        }

        if (st.active_flags.processed_run) {
            pushBool("Step Event", [](const OptoJumpSample& s) { return s.step_event; });
            pushFloat("Contact Time (s)", [](const OptoJumpSample& s) { return s.contact_time_s; });
            pushFloat("Flight Time (s)", [](const OptoJumpSample& s) { return s.flight_time_s; });
            pushFloat("Step Time (s)", [](const OptoJumpSample& s) { return s.step_time_s; });
            pushFloat("Pace (step/s)", [](const OptoJumpSample& s) { return s.pace_steps_per_s; });
            pushFloat("Step Length", [](const OptoJumpSample& s) { return s.step_length_mm; });
            pushFloat("Stride Length", [](const OptoJumpSample& s) { return s.stride_length_mm; });
            pushFloat("Speed", [](const OptoJumpSample& s) { return s.speed_m_s; });
            pushFloat("Acceleration (m/s2)", [](const OptoJumpSample& s) { return s.acceleration_m_s2; });
            pushFloat("Contact Phase (s)", [](const OptoJumpSample& s) { return s.contact_phase_s; });
            pushFloat("Foot Flat (s)", [](const OptoJumpSample& s) { return s.foot_flat_s; });
            pushFloat("Propulsive Phase (s)", [](const OptoJumpSample& s) { return s.propulsive_phase_s; });
            pushInt("Step Counter", [](const OptoJumpSample& s) { return s.step_counter; });
        }

        if (st.active_flags.diagnostics) {
            pushFloat("SRAM Fill (%)", [](const OptoJumpSample& s) { return s.sram_fill_pct; });
            pushInt("Dropped Frames", [](const OptoJumpSample& s) { return s.dropped_frames; });
            pushBool("Low Battery", [](const OptoJumpSample& s) { return s.low_battery; });
            pushBool("Battery Supply", [](const OptoJumpSample& s) { return s.battery_supply; });
        }
    }

    if (flush_all) {
        st.pending_final_flush = false;
    }
    return okStatus();
}

} // extern "C"
