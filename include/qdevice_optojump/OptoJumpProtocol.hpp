#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace qdevice_optojump {

// USB FTDI VID/PIDs observed in Microgate.UsbLibrary.dll & OptojumpNext.exe
inline constexpr uint32_t kOptoJumpHw1VidPid  = 0x04036001u; // FT232R
inline constexpr uint32_t kOptoJumpHw2VidPid  = 0x04036015u; // FT-X
inline constexpr uint32_t kOptoJumpLegacyId   = 0x16D00963u; // Legacy OptoRx interface

enum class OJCommand : uint8_t {
    PowerOffRxBars = 124, // 0x7C
    GetSystemConf  = 125, // 0x7D
    StopAcq        = 126, // 0x7E
    StartAcq       = 127, // 0x7F
};

enum class OJResolution : uint8_t {
    Res32 = 0, // 32 LEDs/m (~31.25 mm)
    Res96 = 1, // 96 LEDs/m (~10.4167 mm)
};

enum class OJBarType : uint8_t {
    OptoJump = 0,
    OptoGait = 1,
};

struct OJFrameHeader {
    uint16_t raw[2] = {0, 0};

    uint8_t numRxDevices() const { return static_cast<uint8_t>((raw[0] & 0x7F00u) >> 8); }
    bool xyAxis() const { return (raw[0] & 0x0020u) != 0; }
    bool rxResolution32() const { return (raw[0] & 0x0010u) != 0; }
    bool rxResolution96() const { return (raw[0] & 0x0008u) != 0; }
    bool supplyFromBattery() const { return (raw[0] & 0x0004u) != 0; }
    bool batteryRecharge() const { return (raw[0] & 0x0002u) != 0; }
    bool lowBattery() const { return (raw[0] & 0x0001u) != 0; }

    bool inputBlue() const { return (raw[1] & 0x2000u) != 0; }         // NC jack
    bool inputGreen() const { return (raw[1] & 0x1000u) != 0; }        // NO jack
    bool ackSysConfigFrame() const { return (raw[1] & 0x0800u) != 0; }
    bool ackClearTimer() const { return (raw[1] & 0x0400u) != 0; }
    uint16_t timeCounterMs() const { return static_cast<uint16_t>(raw[1] & 0x03FFu); }
};

struct OJFrameEOF {
    uint16_t raw = 0;

    int frameCounter() const { return static_cast<int>(raw & 0x003Fu); }
    int sramFillLevel() const { return static_cast<int>((raw & 0x7F00u) >> 8); }
};

struct OJBarInfo {
    OJResolution resolution = OJResolution::Res96;
    OJBarType barType = OJBarType::OptoJump;
    std::string version;
};

struct OJSysConfig {
    uint16_t raw[3] = {0, 0, 0};
    std::vector<OJBarInfo> bars;

    std::string fwVersionPic() const;
    std::string fwVersionLogic() const;
    OJBarType interfaceType() const;
    uint8_t numBarsYAxis() const { return static_cast<uint8_t>((raw[2] & 0x7F00u) >> 8); }
    uint8_t numBarsXAxis() const { return static_cast<uint8_t>(raw[2] & 0x007Fu); }

    void addBarWord(uint16_t word);
};

struct RxBarStatus {
    bool interrupted = false; // bit 14 (0x4000)
    uint16_t position = 0;    // bits 13..0 (0x3FFF)
};

struct ExternalEvent {
    bool ncContact = false;   // bit 11 (0x0800): true = Blue (NC), false = Green (NO)
    float subMsOffsetUs = 0;  // ((word & 0x0780) >> 7) * 62.5 us
    uint8_t deviceNumber = 0; // bits 6..0 (0x007F)
};

struct ParsedFrame {
    OJFrameHeader header;
    OJFrameEOF eof;
    std::optional<OJSysConfig> sysConfig;
    std::vector<RxBarStatus> rxBarStatus;
    std::vector<ExternalEvent> externalEvents;
};

/// Build standard 4-byte command frame: [0xAA, cmd, 0x00, 0xAB].
std::array<uint8_t, 4> buildCmdFrame(OJCommand cmd);

/// Stateful parser matching Microgate.OptoJump.OJProtoParser.
class OJProtoParser {
public:
    void reset();

    /// Feed a single 16-bit big-endian word. Returns true when a complete frame (EOF) is ready.
    bool addWord(uint16_t word);

    /// Feed raw USB bytes (assembled as big-endian 16-bit words) and append completed frames to `out`.
    void feedBytes(const uint8_t* data, size_t len, std::vector<ParsedFrame>& out);

    const ParsedFrame& lastFrame() const { return current_frame_; }

private:
    enum class State : uint8_t {
        WaitHeader = 0,
        ReadSysConfigData = 1,
        ReadSysConfigRxBars = 2,
        ReadAcqEvents = 3,
    };

    State state_ = State::WaitHeader;
    uint16_t last_word_ = 0;
    bool has_pending_byte_ = false;
    uint8_t pending_byte_ = 0;

    uint16_t sys_buf_[3] = {0, 0, 0};
    uint8_t sys_idx_ = 0;

    ParsedFrame current_frame_{};
};

/// LED mask filter (e.g. "66-68,142" or auto-detected blocked LEDs).
class LedFilter {
public:
    void clear();
    void addRange(uint16_t startLed, uint16_t endLed);
    bool parseString(const std::string& spec);
    std::string toString() const;
    bool isMasked(uint16_t ledIndex) const;
    bool empty() const { return ranges_.empty(); }

private:
    std::vector<std::pair<uint16_t, uint16_t>> ranges_;
};

} // namespace qdevice_optojump
