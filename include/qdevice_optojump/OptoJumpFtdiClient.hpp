#pragma once

#include "qdevice_optojump/OptoJumpProtocol.hpp"

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

namespace qdevice_optojump {

struct DiscoveredOptoJumpDevice {
    std::string serial_number;
    std::string description;
    uint32_t vid_pid = 0;
    uint8_t bars_x = 0;
    uint8_t bars_y = 0;
    uint8_t num_rx_devices = 0;
    OJResolution resolution = OJResolution::Res96;
    OJBarType interface_type = OJBarType::OptoJump;
    std::string fw_pic;
    std::string fw_logic;

    uint16_t totalLeds() const {
        const uint16_t perBar = (resolution == OJResolution::Res96) ? 96u : 32u;
        const uint16_t count = (num_rx_devices > 0) ? num_rx_devices : ((bars_x > 0) ? bars_x : 1u);
        return static_cast<uint16_t>(count * perBar);
    }

    float ledStepMm() const {
        // Exact constants from OptojumpNext.exe (USBController.ClassUSBController::get_LedsStep):
        // RES_96 -> 1.042 cm (10.42 mm), RES_32 -> 3.126 cm (31.26 mm).
        return (resolution == OJResolution::Res96) ? 10.42f : 31.26f;
    }
};

struct FrameDelivery {
    ParsedFrame frame;
    uint64_t device_time_ms = 0;
    uint64_t dropped_frames_delta = 0;
    std::chrono::steady_clock::time_point pc_time{};
};

using FrameCallback = std::function<void(const FrameDelivery&)>;

class OptoJumpFtdiClient {
public:
    OptoJumpFtdiClient();
    ~OptoJumpFtdiClient();

    OptoJumpFtdiClient(const OptoJumpFtdiClient&) = delete;
    OptoJumpFtdiClient& operator=(const OptoJumpFtdiClient&) = delete;

    /// Check whether ftd2xx.dll can be loaded on this system.
    static bool isFtdiDriverAvailable(std::string* error_out = nullptr);

    /// Discover connected OptoJump Next bars over FTDI USB (probes each candidate with GET_SYSTEM_CONF).
    static std::vector<DiscoveredOptoJumpDevice> discoverDevices(std::string* error_out = nullptr);

    bool connect(const std::string& serial_number, std::string* error_out = nullptr);
    void disconnect();
    bool isConnected() const { return connected_.load(); }

    bool requestSystemConfig(int timeout_ms = 600, std::string* error_out = nullptr);
    bool startAcquisition(std::string* error_out = nullptr);
    bool stopAcquisition(std::string* error_out = nullptr);

    void setFrameCallback(FrameCallback cb);

    const DiscoveredOptoJumpDevice& deviceInfo() const { return info_; }
    uint64_t totalFramesReceived() const { return frames_received_.load(); }
    uint64_t totalFramesDropped() const { return frames_dropped_.load(); }
    int lastSramFillLevel() const { return last_sram_fill_.load(); }

private:
    bool sendCommand(OJCommand cmd, bool purge_rx_before, std::string* error_out = nullptr);
    void readerLoop();
    void handleFrame(const ParsedFrame& frame, std::chrono::steady_clock::time_point now);

    void* ft_handle_ = nullptr;
    std::atomic<bool> connected_{false};
    std::atomic<bool> stop_requested_{false};
    std::thread reader_thread_;

    mutable std::mutex cb_mutex_;
    FrameCallback frame_callback_;

    mutable std::mutex state_mutex_;
    DiscoveredOptoJumpDevice info_{};
    bool has_sys_config_ = false;
    bool has_ack_clear_timer_ = false;

    uint64_t seconds_passed_ = 0;
    bool has_last_time_counter_ = false;
    uint16_t last_time_counter_ = 0;
    bool has_last_frame_counter_ = false;
    int last_frame_counter_ = 0;

    std::atomic<uint64_t> frames_received_{0};
    std::atomic<uint64_t> frames_dropped_{0};
    std::atomic<int> last_sram_fill_{0};
};

} // namespace qdevice_optojump
