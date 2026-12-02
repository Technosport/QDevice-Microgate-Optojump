#include "qdevice_optojump/OptoJumpProtocol.hpp"

#include <algorithm>
#include <cstdio>
#include <sstream>

namespace qdevice_optojump {

namespace {

std::string formatTwoDecimals(double val) {
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%.2f", val);
    return std::string(buf);
}

} // namespace

std::string OJSysConfig::fwVersionPic() const {
    const int rawVal = static_cast<int>(raw[0] & 0x3FFFu);
    return formatTwoDecimals(static_cast<double>(rawVal) / 100.0);
}

std::string OJSysConfig::fwVersionLogic() const {
    int rawVal = static_cast<int>(raw[1] & 0x3FFFu);
    if (rawVal > 1000) {
        rawVal -= 10000;
    }
    return formatTwoDecimals(static_cast<double>(rawVal) / 100.0);
}

OJBarType OJSysConfig::interfaceType() const {
    const int rawVal = static_cast<int>(raw[1] & 0x3FFFu);
    return (rawVal >= 10000) ? OJBarType::OptoGait : OJBarType::OptoJump;
}

void OJSysConfig::addBarWord(uint16_t word) {
    OJBarInfo info;
    // Verified against Microgate.OptoJump.OJBarInfo::.ctor(bool isResolution32, uint16 version):
    // bit 14 (0x4000) == 1 => RES_32; bit 14 == 0 => RES_96.
    info.resolution = ((word & 0x4000u) != 0) ? OJResolution::Res32 : OJResolution::Res96;
    int v = static_cast<int>(word & 0x3FFFu);
    if (v >= 10000) {
        info.barType = OJBarType::OptoGait;
        v -= 10000;
    } else {
        info.barType = OJBarType::OptoJump;
    }
    info.version = formatTwoDecimals(static_cast<double>(v) / 100.0);
    bars.push_back(std::move(info));
}

std::array<uint8_t, 4> buildCmdFrame(OJCommand cmd) {
    return {0xAAu, static_cast<uint8_t>(cmd), 0x00u, 0xABu};
}

void OJProtoParser::reset() {
    state_ = State::WaitHeader;
    last_word_ = 0;
    has_pending_byte_ = false;
    pending_byte_ = 0;
    sys_idx_ = 0;
    current_frame_ = ParsedFrame{};
}

bool OJProtoParser::addWord(uint16_t word) {
    bool frameCompleted = false;

    // Header detection: (lastWord & 0x8080) == 0x8080 && (word & 0x8000) == 0
    if (((last_word_ & 0x8080u) == 0x8080u) && ((word & 0x8000u) == 0u)) {
        current_frame_ = ParsedFrame{};
        current_frame_.header.raw[0] = last_word_;
        current_frame_.header.raw[1] = word;
        sys_idx_ = 0;

        if (current_frame_.header.ackSysConfigFrame()) {
            state_ = State::ReadSysConfigData;
        } else {
            state_ = State::ReadAcqEvents;
        }
    } else if (state_ != State::WaitHeader) {
        if ((word & 0x8000u) != 0u) {
            current_frame_.eof.raw = word;
            state_ = State::WaitHeader;
            frameCompleted = true;
        } else {
            switch (state_) {
                case State::ReadSysConfigData:
                    sys_buf_[sys_idx_++] = word;
                    if (sys_idx_ == 3) {
                        sys_idx_ = 0;
                        OJSysConfig cfg;
                        cfg.raw[0] = sys_buf_[0];
                        cfg.raw[1] = sys_buf_[1];
                        cfg.raw[2] = sys_buf_[2];
                        current_frame_.sysConfig = cfg;
                        state_ = State::ReadSysConfigRxBars;
                    }
                    break;

                case State::ReadSysConfigRxBars:
                    if (current_frame_.sysConfig.has_value()) {
                        current_frame_.sysConfig->addBarWord(word);
                    }
                    break;

                case State::ReadAcqEvents:
                    if ((word & 0x7000u) == 0x7000u) {
                        ExternalEvent ev;
                        ev.ncContact = (word & 0x0800u) != 0u;
                        ev.subMsOffsetUs = static_cast<float>((word & 0x0780u) >> 7) * 62.5f;
                        ev.deviceNumber = static_cast<uint8_t>(word & 0x007Fu);
                        current_frame_.externalEvents.push_back(ev);
                    } else {
                        RxBarStatus st;
                        st.interrupted = (word & 0x4000u) != 0u;
                        st.position = static_cast<uint16_t>(word & 0x3FFFu);
                        current_frame_.rxBarStatus.push_back(st);
                    }
                    break;

                case State::WaitHeader:
                    break;
            }
        }
    }

    last_word_ = word;
    return frameCompleted;
}

void OJProtoParser::feedBytes(const uint8_t* data, size_t len, std::vector<ParsedFrame>& out) {
    if (!data || len == 0) {
        return;
    }
    size_t i = 0;
    if (has_pending_byte_) {
        const uint16_t word = static_cast<uint16_t>((static_cast<uint16_t>(pending_byte_) << 8) | data[0]);
        has_pending_byte_ = false;
        if (addWord(word)) {
            out.push_back(current_frame_);
        }
        i = 1;
    }
    while (i + 1 < len) {
        const uint16_t word = static_cast<uint16_t>((static_cast<uint16_t>(data[i]) << 8) | data[i + 1]);
        if (addWord(word)) {
            out.push_back(current_frame_);
        }
        i += 2;
    }
    if (i < len) {
        has_pending_byte_ = true;
        pending_byte_ = data[i];
    }
}

void LedFilter::clear() {
    ranges_.clear();
}

void LedFilter::addRange(uint16_t startLed, uint16_t endLed) {
    if (startLed > endLed) {
        std::swap(startLed, endLed);
    }
    ranges_.emplace_back(startLed, endLed);
}

bool LedFilter::parseString(const std::string& spec) {
    ranges_.clear();
    if (spec.empty()) {
        return true;
    }
    std::stringstream ss(spec);
    std::string token;
    while (std::getline(ss, token, ',')) {
        // Trim whitespace
        const auto first = token.find_first_not_of(" \t\r\n");
        if (first == std::string::npos) {
            continue;
        }
        const auto last = token.find_last_not_of(" \t\r\n");
        token = token.substr(first, last - first + 1);

        const auto dash = token.find('-');
        try {
            if (dash == std::string::npos) {
                const int v = std::stoi(token);
                if (v < 0 || v > 16383) return false;
                addRange(static_cast<uint16_t>(v), static_cast<uint16_t>(v));
            } else {
                const int a = std::stoi(token.substr(0, dash));
                const int b = std::stoi(token.substr(dash + 1));
                if (a < 0 || a > 16383 || b < 0 || b > 16383) return false;
                addRange(static_cast<uint16_t>(a), static_cast<uint16_t>(b));
            }
        } catch (...) {
            return false;
        }
    }
    return true;
}

std::string LedFilter::toString() const {
    std::ostringstream oss;
    for (size_t i = 0; i < ranges_.size(); ++i) {
        if (i > 0) oss << ",";
        if (ranges_[i].first == ranges_[i].second) {
            oss << ranges_[i].first;
        } else {
            oss << ranges_[i].first << "-" << ranges_[i].second;
        }
    }
    return oss.str();
}

bool LedFilter::isMasked(uint16_t ledIndex) const {
    for (const auto& r : ranges_) {
        if (ledIndex >= r.first && ledIndex <= r.second) {
            return true;
        }
    }
    return false;
}

} // namespace qdevice_optojump
