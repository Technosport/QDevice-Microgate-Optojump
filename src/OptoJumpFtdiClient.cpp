#include "qdevice_optojump/OptoJumpFtdiClient.hpp"

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#endif

#include <cstring>
#include <sstream>

namespace qdevice_optojump {

namespace {

#ifdef _WIN32
using FT_HANDLE = void*;
using FT_STATUS = unsigned long;
constexpr FT_STATUS FT_OK = 0;
constexpr unsigned long FT_OPEN_BY_SERIAL_NUMBER = 1;
constexpr unsigned long FT_PURGE_RX = 1;
constexpr unsigned short FT_FLOW_RTS_CTS = 0x0100;

struct FT_DEVICE_LIST_INFO_NODE {
    unsigned long Flags;
    unsigned long Type;
    unsigned long ID;
    unsigned long LocId;
    char SerialNumber[16];
    char Description[64];
    FT_HANDLE ftHandle;
};

struct FtdiApi {
    HMODULE dll = nullptr;
    FT_STATUS(__stdcall* CreateDeviceInfoList)(unsigned long*) = nullptr;
    FT_STATUS(__stdcall* GetDeviceInfoList)(FT_DEVICE_LIST_INFO_NODE*, unsigned long*) = nullptr;
    FT_STATUS(__stdcall* OpenEx)(void*, unsigned long, FT_HANDLE*) = nullptr;
    FT_STATUS(__stdcall* Close)(FT_HANDLE) = nullptr;
    FT_STATUS(__stdcall* ResetDevice)(FT_HANDLE) = nullptr;
    FT_STATUS(__stdcall* Purge)(FT_HANDLE, unsigned long) = nullptr;
    FT_STATUS(__stdcall* SetLatencyTimer)(FT_HANDLE, unsigned char) = nullptr;
    FT_STATUS(__stdcall* SetUSBParameters)(FT_HANDLE, unsigned long, unsigned long) = nullptr;
    FT_STATUS(__stdcall* SetChars)(FT_HANDLE, unsigned char, unsigned char, unsigned char, unsigned char) = nullptr;
    FT_STATUS(__stdcall* SetTimeouts)(FT_HANDLE, unsigned long, unsigned long) = nullptr;
    FT_STATUS(__stdcall* SetDeadmanTimeout)(FT_HANDLE, unsigned long) = nullptr;
    FT_STATUS(__stdcall* SetFlowControl)(FT_HANDLE, unsigned short, unsigned char, unsigned char) = nullptr;
    FT_STATUS(__stdcall* GetQueueStatus)(FT_HANDLE, unsigned long*) = nullptr;
    FT_STATUS(__stdcall* Read)(FT_HANDLE, void*, unsigned long, unsigned long*) = nullptr;
    FT_STATUS(__stdcall* Write)(FT_HANDLE, void*, unsigned long, unsigned long*) = nullptr;

    bool loaded() const {
        return dll && CreateDeviceInfoList && GetDeviceInfoList && OpenEx && Close &&
               ResetDevice && Purge && SetLatencyTimer && SetUSBParameters && SetChars &&
               SetTimeouts && SetFlowControl && GetQueueStatus && Read && Write;
    }
};

FtdiApi& getFtdiApi(std::string* err = nullptr) {
    static std::mutex init_mtx;
    static FtdiApi api;
    std::lock_guard<std::mutex> lk(init_mtx);
    if (!api.dll) {
        api.dll = LoadLibraryA("ftd2xx.dll");
        if (!api.dll) {
            if (err) *err = "Unable to load ftd2xx.dll (install Microgate/FTDI D2XX 64-bit driver).";
            return api;
        }
        auto load = [&](auto& fn, const char* name) {
            fn = reinterpret_cast<std::decay_t<decltype(fn)>>(GetProcAddress(api.dll, name));
        };
        load(api.CreateDeviceInfoList, "FT_CreateDeviceInfoList");
        load(api.GetDeviceInfoList, "FT_GetDeviceInfoList");
        load(api.OpenEx, "FT_OpenEx");
        load(api.Close, "FT_Close");
        load(api.ResetDevice, "FT_ResetDevice");
        load(api.Purge, "FT_Purge");
        load(api.SetLatencyTimer, "FT_SetLatencyTimer");
        load(api.SetUSBParameters, "FT_SetUSBParameters");
        load(api.SetChars, "FT_SetChars");
        load(api.SetTimeouts, "FT_SetTimeouts");
        load(api.SetDeadmanTimeout, "FT_SetDeadmanTimeout");
        load(api.SetFlowControl, "FT_SetFlowControl");
        load(api.GetQueueStatus, "FT_GetQueueStatus");
        load(api.Read, "FT_Read");
        load(api.Write, "FT_Write");
    }
    if (!api.loaded() && err) {
        *err = "ftd2xx.dll loaded, but one or more required FT_* entry points are missing.";
    }
    return api;
}

bool initOptoJumpFtdiHandle(FtdiApi& api, FT_HANDLE h, std::string* err) {
    auto check = [&](FT_STATUS st, const char* step) -> bool {
        if (st != FT_OK) {
            if (err) {
                std::ostringstream oss;
                oss << "FTDI " << step << " failed (FT_STATUS=" << st << ")";
                *err = oss.str();
            }
            return false;
        }
        return true;
    };

    // Exact sequence from Microgate.OptoJump.OptoJumpUSBTransport::InitFTDI
    if (!check(api.ResetDevice(h), "ResetDevice")) return false;
    if (!check(api.Purge(h, FT_PURGE_RX), "Purge(1)")) return false;
    if (!check(api.SetLatencyTimer(h, 2), "SetLatencyTimer(2)")) return false;
    if (!check(api.SetUSBParameters(h, 16384, 0), "SetUSBParameters(16384)")) return false;
    if (!check(api.SetChars(h, 0xAB, 1, 0, 0), "SetChars(0xAB)")) return false;
    if (!check(api.SetTimeouts(h, 1000, 100), "SetTimeouts(1000,100)")) return false;
    if (api.SetDeadmanTimeout) {
        if (!check(api.SetDeadmanTimeout(h, 4000), "SetDeadmanTimeout(4000)")) return false;
    }
    if (!check(api.SetFlowControl(h, FT_FLOW_RTS_CTS, 0, 0), "SetFlowControl(RTS_CTS)")) return false;
    Sleep(200);
    if (!check(api.Purge(h, FT_PURGE_RX), "Purge(2)")) return false;
    return true;
}

bool isCandidateFtdiDevice(const FT_DEVICE_LIST_INFO_NODE& node) {
    const std::string desc(node.Description);
    if (desc.find("Microgate BT Dongle") != std::string::npos) {
        return false;
    }
    if (node.ID == kOptoJumpHw1VidPid ||
        node.ID == kOptoJumpHw2VidPid ||
        node.ID == kOptoJumpLegacyId) {
        return true;
    }
    // Also accept any FTDI device explicitly describing OptoJump/Microgate
    if (desc.find("Opto") != std::string::npos || desc.find("Microgate") != std::string::npos) {
        return true;
    }
    return false;
}
#endif

} // namespace

OptoJumpFtdiClient::OptoJumpFtdiClient() = default;

OptoJumpFtdiClient::~OptoJumpFtdiClient() {
    disconnect();
}

bool OptoJumpFtdiClient::isFtdiDriverAvailable(std::string* error_out) {
#ifdef _WIN32
    return getFtdiApi(error_out).loaded();
#else
    if (error_out) *error_out = "FTDI D2XX transport is only implemented on Windows.";
    return false;
#endif
}

std::vector<DiscoveredOptoJumpDevice> OptoJumpFtdiClient::discoverDevices(std::string* error_out) {
    std::vector<DiscoveredOptoJumpDevice> found;
#ifdef _WIN32
    auto& api = getFtdiApi(error_out);
    if (!api.loaded()) {
        return found;
    }

    unsigned long num_devs = 0;
    if (api.CreateDeviceInfoList(&num_devs) != FT_OK || num_devs == 0) {
        return found;
    }

    std::vector<FT_DEVICE_LIST_INFO_NODE> nodes(num_devs);
    if (api.GetDeviceInfoList(nodes.data(), &num_devs) != FT_OK) {
        if (error_out) *error_out = "FT_GetDeviceInfoList failed.";
        return found;
    }

    for (unsigned long i = 0; i < num_devs; ++i) {
        const auto& n = nodes[i];
        if (!isCandidateFtdiDevice(n)) {
            continue;
        }
        const std::string serial(n.SerialNumber);
        if (serial.empty()) {
            continue;
        }

        // Probe with GET_SYSTEM_CONF to verify it is an OptoJump Next interface
        OptoJumpFtdiClient probe;
        std::string probe_err;
        if (probe.connect(serial, &probe_err)) {
            if (probe.requestSystemConfig(700, &probe_err)) {
                DiscoveredOptoJumpDevice dev = probe.deviceInfo();
                dev.description = std::string(n.Description);
                dev.vid_pid = n.ID;
                found.push_back(std::move(dev));
            }
            probe.disconnect();
        }
    }
#else
    if (error_out) *error_out = "FTDI D2XX discovery is only implemented on Windows.";
#endif
    return found;
}

bool OptoJumpFtdiClient::connect(const std::string& serial_number, std::string* error_out) {
    disconnect();
#ifdef _WIN32
    auto& api = getFtdiApi(error_out);
    if (!api.loaded()) {
        return false;
    }

    FT_HANDLE h = nullptr;
    std::string serial_copy = serial_number;
    const FT_STATUS st = api.OpenEx(static_cast<void*>(serial_copy.data()), FT_OPEN_BY_SERIAL_NUMBER, &h);
    if (st != FT_OK || !h) {
        if (error_out) {
            std::ostringstream oss;
            oss << "Cannot open FTDI device '" << serial_number << "' (FT_STATUS=" << st << ")";
            *error_out = oss.str();
        }
        return false;
    }

    if (!initOptoJumpFtdiHandle(api, h, error_out)) {
        api.Close(h);
        return false;
    }

    ft_handle_ = h;
    {
        std::lock_guard<std::mutex> lk(state_mutex_);
        info_ = DiscoveredOptoJumpDevice{};
        info_.serial_number = serial_number;
        has_sys_config_ = false;
        has_ack_clear_timer_ = false;
        seconds_passed_ = 0;
        has_last_time_counter_ = false;
        last_time_counter_ = 0;
        has_last_frame_counter_ = false;
        last_frame_counter_ = 0;
    }
    frames_received_.store(0);
    frames_dropped_.store(0);
    last_sram_fill_.store(0);
    stop_requested_.store(false);
    connected_.store(true);

    reader_thread_ = std::thread(&OptoJumpFtdiClient::readerLoop, this);
    return true;
#else
    (void)serial_number;
    if (error_out) *error_out = "FTDI D2XX is only implemented on Windows.";
    return false;
#endif
}

void OptoJumpFtdiClient::disconnect() {
    stop_requested_.store(true);
    if (connected_.load()) {
        std::string ignored;
        sendCommand(OJCommand::StopAcq, false, &ignored);
    }
    if (reader_thread_.joinable()) {
        reader_thread_.join();
    }
#ifdef _WIN32
    if (ft_handle_) {
        auto& api = getFtdiApi();
        if (api.Close) {
            api.Close(ft_handle_);
        }
        ft_handle_ = nullptr;
    }
#endif
    connected_.store(false);
}

bool OptoJumpFtdiClient::sendCommand(OJCommand cmd, bool purge_rx_before, std::string* error_out) {
#ifdef _WIN32
    if (!ft_handle_) {
        if (error_out) *error_out = "FTDI device not open.";
        return false;
    }
    auto& api = getFtdiApi(error_out);
    if (!api.loaded()) return false;

    if (purge_rx_before) {
        api.Purge(ft_handle_, FT_PURGE_RX);
    }

    auto frame = buildCmdFrame(cmd);
    unsigned long written = 0;
    const FT_STATUS st = api.Write(ft_handle_, frame.data(), static_cast<unsigned long>(frame.size()), &written);
    if (st != FT_OK || written != frame.size()) {
        if (error_out) {
            std::ostringstream oss;
            oss << "FT_Write failed (FT_STATUS=" << st << ", written=" << written << ")";
            *error_out = oss.str();
        }
        return false;
    }
    return true;
#else
    (void)cmd;
    (void)purge_rx_before;
    if (error_out) *error_out = "Not supported on this platform.";
    return false;
#endif
}

bool OptoJumpFtdiClient::requestSystemConfig(int timeout_ms, std::string* error_out) {
    {
        std::lock_guard<std::mutex> lk(state_mutex_);
        has_sys_config_ = false;
    }
    if (!sendCommand(OJCommand::GetSystemConf, true, error_out)) {
        return false;
    }

    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    while (std::chrono::steady_clock::now() < deadline) {
        {
            std::lock_guard<std::mutex> lk(state_mutex_);
            if (has_sys_config_) {
                return true;
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    if (error_out) *error_out = "Timed out waiting for OptoJump GET_SYSTEM_CONF response.";
    return false;
}

bool OptoJumpFtdiClient::startAcquisition(std::string* error_out) {
    {
        std::lock_guard<std::mutex> lk(state_mutex_);
        has_ack_clear_timer_ = false;
        seconds_passed_ = 0;
        has_last_time_counter_ = false;
        last_time_counter_ = 0;
        has_last_frame_counter_ = false;
        last_frame_counter_ = 0;
    }
    frames_received_.store(0);
    frames_dropped_.store(0);
    return sendCommand(OJCommand::StartAcq, true, error_out);
}

bool OptoJumpFtdiClient::stopAcquisition(std::string* error_out) {
    return sendCommand(OJCommand::StopAcq, false, error_out);
}

void OptoJumpFtdiClient::setFrameCallback(FrameCallback cb) {
    std::lock_guard<std::mutex> lk(cb_mutex_);
    frame_callback_ = std::move(cb);
}

void OptoJumpFtdiClient::readerLoop() {
#ifdef _WIN32
    auto& api = getFtdiApi();
    if (!api.loaded()) return;

    OJProtoParser parser;
    std::vector<uint8_t> rx_buf(4096);
    std::vector<ParsedFrame> frames;
    frames.reserve(64);

    while (!stop_requested_.load()) {
        unsigned long queued = 0;
        if (api.GetQueueStatus(ft_handle_, &queued) != FT_OK) {
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
            continue;
        }
        if (queued == 0) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            continue;
        }

        const unsigned long to_read = (queued > rx_buf.size()) ? static_cast<unsigned long>(rx_buf.size()) : queued;
        unsigned long bytes_read = 0;
        if (api.Read(ft_handle_, rx_buf.data(), to_read, &bytes_read) != FT_OK || bytes_read == 0) {
            continue;
        }

        const auto now = std::chrono::steady_clock::now();
        frames.clear();
        parser.feedBytes(rx_buf.data(), bytes_read, frames);
        for (const auto& f : frames) {
            handleFrame(f, now);
        }
    }
#endif
}

void OptoJumpFtdiClient::handleFrame(const ParsedFrame& frame, std::chrono::steady_clock::time_point now) {
    uint64_t dev_time_ms = 0;
    uint64_t dropped_delta = 0;

    {
        std::lock_guard<std::mutex> lk(state_mutex_);

        const uint16_t tc = frame.header.timeCounterMs();
        if (frame.header.ackClearTimer()) {
            has_ack_clear_timer_ = true;
            seconds_passed_ = 0;
            has_last_time_counter_ = false;
            has_last_frame_counter_ = false;
        } else if (has_last_time_counter_) {
            // Exact Microgate.UsbLibrary OptoJump::HandleParsedFrame rollover logic:
            // increment secondsPassed on tc == 0 rollover frame, plus safety fallback
            // if a tc == 0 heartbeat was dropped and tc wrapped (tc < last_time_counter_).
            if (tc == 0 || tc < last_time_counter_) {
                seconds_passed_ += 1;
            }
        }
        last_time_counter_ = tc;
        has_last_time_counter_ = true;
        dev_time_ms = seconds_passed_ * 1000ull + static_cast<uint64_t>(tc);

        const int fc = frame.eof.frameCounter();
        if (has_last_frame_counter_) {
            // Some OptoJump firmwares (e.g., PIC 1.03 / Logic 1.05) emit FC=0 on heartbeat frames;
            // only flag dropped frames when FrameCounter is actively incrementing.
            if (!(fc == 0 && last_frame_counter_ == 0)) {
                const int expected = (last_frame_counter_ + 1) & 0x3F;
                if (fc != expected) {
                    const int gap = (fc - expected + 64) & 0x3F;
                    dropped_delta = static_cast<uint64_t>(gap);
                }
            }
        }
        last_frame_counter_ = fc;
        has_last_frame_counter_ = true;

        if (frame.header.numRxDevices() > 0) {
            info_.num_rx_devices = frame.header.numRxDevices();
        }
        if (frame.header.rxResolution96()) {
            info_.resolution = OJResolution::Res96;
        } else if (frame.header.rxResolution32()) {
            info_.resolution = OJResolution::Res32;
        }

        if (frame.header.ackSysConfigFrame() && frame.sysConfig.has_value()) {
            const auto& sc = *frame.sysConfig;
            info_.bars_x = sc.numBarsXAxis();
            info_.bars_y = sc.numBarsYAxis();
            info_.interface_type = sc.interfaceType();
            info_.fw_pic = sc.fwVersionPic();
            info_.fw_logic = sc.fwVersionLogic();
            if (!sc.bars.empty()) {
                info_.resolution = sc.bars[0].resolution;
            }
            has_sys_config_ = true;
        }
    }

    frames_received_.fetch_add(1);
    if (dropped_delta > 0) {
        frames_dropped_.fetch_add(dropped_delta);
    }
    last_sram_fill_.store(frame.eof.sramFillLevel());

    FrameCallback cb;
    {
        std::lock_guard<std::mutex> lk(cb_mutex_);
        cb = frame_callback_;
    }
    if (cb) {
        FrameDelivery del;
        del.frame = frame;
        del.device_time_ms = dev_time_ms;
        del.dropped_frames_delta = dropped_delta;
        del.pc_time = now;
        cb(del);
    }
}

} // namespace qdevice_optojump
