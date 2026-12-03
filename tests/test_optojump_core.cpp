#include "qdevice_optojump/OptoJumpProtocol.hpp"
#include "qdevice_optojump/OptoJumpSampleBuffer.hpp"
#include "qdevice_optojump/RunningMetricsEngine.hpp"

#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#define CHECK(cond)                                                                                \
    do {                                                                                           \
        if (!(cond)) {                                                                             \
            std::cerr << "[FAIL] " << __FILE__ << ":" << __LINE__ << " CHECK(" #cond ") failed\n"; \
            std::exit(1);                                                                          \
        }                                                                                          \
    } while (0)

using namespace qdevice_optojump;

namespace {

void pushWordBE(std::vector<uint8_t>& bytes, uint16_t w) {
    bytes.push_back(static_cast<uint8_t>((w >> 8) & 0xFFu));
    bytes.push_back(static_cast<uint8_t>(w & 0xFFu));
}

ParsedFrame makeRleSpanFrame(uint16_t startLed, uint16_t endLed, bool on) {
    ParsedFrame f;
    if (on) {
        if (startLed > 0) {
            f.rxBarStatus.push_back({false, 0});
        }
        f.rxBarStatus.push_back({true, startLed});
        f.rxBarStatus.push_back({false, static_cast<uint16_t>(endLed + 1)});
    } else {
        f.rxBarStatus.push_back({false, 0});
    }
    return f;
}

void testCommandFrame() {
    auto cmd = buildCmdFrame(OJCommand::StartAcq);
    CHECK(cmd[0] == 0xAAu);
    CHECK(cmd[1] == 0x7Fu);
    CHECK(cmd[2] == 0x00u);
    CHECK(cmd[3] == 0xABu);
}

void testProtoParserSysConfigAndAcq() {
    OJProtoParser parser;
    std::vector<uint8_t> stream;

    // 1) SysConfig frame: 2 bars, RES_96, AckSysConfigFrame=1, TimeCounter=42
    const uint16_t hdr0 = static_cast<uint16_t>(0x8080u | (2u << 8) | 0x0008u);
    const uint16_t hdr1 = static_cast<uint16_t>(0x0800u | 42u);
    pushWordBE(stream, hdr0);
    pushWordBE(stream, hdr1);
    pushWordBE(stream, 106u); // FW PIC 1.06
    pushWordBE(stream, 205u); // FW Logic 2.05 (OptoJump)
    pushWordBE(stream, 2u);   // 0 Y bars, 2 X bars
    pushWordBE(stream, 110u); // Bar 1: bit14=0 => RES_96, v1.10
    pushWordBE(stream, 110u); // Bar 2: bit14=0 => RES_96, v1.10
    pushWordBE(stream, 0x8000u | 1u);

    // 2) Acquisition frame: RLE LED 50..65 interrupted, ExternalEvent Green subMs=4*62.5us=250us
    const uint16_t ahdr0 = static_cast<uint16_t>(0x8080u | (2u << 8) | 0x0008u);
    const uint16_t ahdr1 = static_cast<uint16_t>(0x1000u | 100u);
    pushWordBE(stream, ahdr0);
    pushWordBE(stream, ahdr1);
    pushWordBE(stream, 0x0000u | 0u);
    pushWordBE(stream, 0x4000u | 50u);
    pushWordBE(stream, 0x0000u | 66u);
    pushWordBE(stream, 0x7000u | (4u << 7) | 1u);
    pushWordBE(stream, 0x8000u | (10u << 8) | 2u);

    std::vector<ParsedFrame> frames;
    parser.feedBytes(stream.data(), 5, frames);
    parser.feedBytes(stream.data() + 5, stream.size() - 5, frames);

    CHECK(frames.size() == 2);
    CHECK(frames[0].header.numRxDevices() == 2);
    CHECK(frames[0].header.rxResolution96());
    CHECK(frames[0].sysConfig.has_value());
    CHECK(frames[0].sysConfig->numBarsXAxis() == 2);
    CHECK(frames[0].sysConfig->fwVersionPic() == "1.06");
    CHECK(frames[0].sysConfig->fwVersionLogic() == "2.05");
    CHECK(frames[0].sysConfig->bars.size() == 2);
    CHECK(frames[0].sysConfig->bars[0].resolution == OJResolution::Res96);

    CHECK(frames[1].header.inputGreen());
    CHECK(frames[1].header.timeCounterMs() == 100);
    CHECK(frames[1].rxBarStatus.size() == 3);
    CHECK(frames[1].externalEvents.size() == 1);
    CHECK(!frames[1].externalEvents[0].ncContact);
    CHECK(std::fabs(frames[1].externalEvents[0].subMsOffsetUs - 250.0f) < 0.01f);
    CHECK(frames[1].eof.frameCounter() == 2);
    CHECK(frames[1].eof.sramFillLevel() == 10);
}

void testLedFilter() {
    LedFilter f;
    CHECK(f.parseString("66-68, 142"));
    CHECK(!f.isMasked(65));
    CHECK(f.isMasked(66));
    CHECK(f.isMasked(67));
    CHECK(f.isMasked(68));
    CHECK(!f.isMasked(69));
    CHECK(f.isMasked(142));
}

void testRunningEngineTreadmillOfficialMetricsAndSubPhases() {
    RunningConfig cfg;
    cfg.mode = RunMode::Treadmill;
    cfg.direction = RunDirection::OppositeSide;
    cfg.step_length_mode = StepLengthMode::TipToTip;
    cfg.treadmill_speed_kmh = 10.8f; // 3.0 m/s
    cfg.min_contact_time_ms = 20;
    cfg.min_flight_time_ms = 20;
    cfg.max_flight_time_ms = 2000;
    cfg.gaitr_in_leds = 0;
    cfg.gaitr_out_leds = 0;
    cfg.foot_flat_tol_leds = 1;
    cfg.total_leds = 192;
    cfg.led_step_mm = 10.42f;

    LedFilter filter;
    RunningMetricsEngine engine;
    engine.configure(cfg, filter);

    // Simulate 4 realistic running steps with ContactPhase (40ms), FootFlat (120ms), PropulsivePhase (100ms)
    // Total Contact = 260 ms, Flight = 40 ms -> StepTime = FootStrike[n] - FootStrike[n-1] = 300 ms
    uint64_t t = 0;
    OptoJumpSample last{};
    int step_event_count = 0;

    // Initial 100 ms flight before first contact
    engine.applyFrameState(makeRleSpanFrame(0, 0, false), 0);
    for (int ms = 0; ms < 100; ++ms) {
        last = engine.stepMs(t++);
    }

    for (int step = 0; step < 4; ++step) {
        // Simulate real moving treadmill belt at 3.0 m/s (-3.0 mm/ms in bar coordinates!):
        // At strike (ms=0), heel lands at LED 100 (1042 mm), full foot spans 24 LEDs (25.0 cm).
        // As ms increases, the planted foot slides backward with the belt by -3.0 mm/ms!
        for (int ms = 0; ms < 260; ++ms) {
            const float slide_leds = (3.0f * static_cast<float>(ms)) / cfg.led_step_mm;
            int rear_led = 100 - static_cast<int>(std::lround(slide_leds));
            int front_led = rear_led + 24;
            if (ms < 40) {
                // Heel strike phase: only rear 4 LEDs touching
                front_led = rear_led + 3;
            } else if (ms >= 160) {
                // Propulsive phase: heel lifted, only front 10 LEDs touching
                rear_led = front_led - 10;
            }
            engine.applyFrameState(
                makeRleSpanFrame(static_cast<uint16_t>(rear_led), static_cast<uint16_t>(front_led), true), 0);
            last = engine.stepMs(t++);
            step_event_count += last.step_event;
        }
        // Flight phase: 40 ms clear
        engine.applyFrameState(makeRleSpanFrame(0, 0, false), 0);
        for (int ms = 0; ms < 40; ++ms) {
            last = engine.stepMs(t++);
            step_event_count += last.step_event;
        }
    }

    const auto& steps = engine.completedSteps();
    CHECK(steps.size() == 4);
    CHECK(step_event_count == 4);

    // Check 4th step (index 3)
    const auto& s4 = steps[3];
    CHECK(std::fabs(s4.contact_time_s - 0.260f) < 0.002f);
    CHECK(std::fabs(s4.flight_time_s - 0.040f) < 0.002f);
    CHECK(std::fabs(s4.step_time_s - 0.300f) < 0.002f);
    CHECK(std::fabs(s4.pace_steps_per_s - (1.0f / 0.300f)) < 0.05f);
    // Belt-compensated foot length must stay ~260 mm (25 LEDs * 10.42 mm), NOT ~1000 mm!
    CHECK(s4.foot_length_mm > 240.0f && s4.foot_length_mm < 280.0f);
    // Step length = 3.0 m/s * 0.300 s = 900.0 mm
    CHECK(std::fabs(s4.step_length_mm - 900.0f) < 15.0f);
    // Stride length = 2 * 900.0 mm = 1800.0 mm
    CHECK(std::fabs(s4.stride_length_mm - 1800.0f) < 30.0f);
    // Speed = 3.0 m/s, constant speed => acceleration ~= 0
    CHECK(std::fabs(s4.speed_m_s - 3.0f) < 0.06f);
    CHECK(std::fabs(s4.acceleration_m_s2) < 0.2f);
    // Sub-phases: CP=0.040s, FF=0.120s, PP=0.100s -> sum == 0.260s
    CHECK(std::fabs(s4.contact_phase_s - 0.040f) < 0.002f);
    CHECK(std::fabs(s4.foot_flat_s - 0.120f) < 0.002f);
    CHECK(std::fabs(s4.propulsive_phase_s - 0.100f) < 0.002f);
    CHECK(std::fabs((s4.contact_phase_s + s4.foot_flat_s + s4.propulsive_phase_s) - s4.contact_time_s) < 0.002f);

    // Test TSV export
    const auto tmp_tsv = std::filesystem::temp_directory_path() / "optojump_test_steps.tsv";
    StepExportMetadata meta;
    meta.device_serial = "TEST001";
    meta.bars_count = 2;
    meta.config = cfg;
    meta.source_label = "UnitTest";
    std::string err;
    CHECK(writeStepsTsv(tmp_tsv.string(), steps, meta, &err));
    {
        std::ifstream ifs(tmp_tsv);
        std::string content((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
        CHECK(content.find("Step\tFootStrike (s)\tToeOff (s)\tContact Time (s)") != std::string::npos);
        CHECK(content.find("4\t") != std::string::npos);
    }
    std::error_code ec;
    std::filesystem::remove(tmp_tsv, ec);
}

void testOvergroundStepLengthAndGaitRFilter() {
    RunningConfig cfg;
    cfg.mode = RunMode::Overground;
    cfg.direction = RunDirection::OppositeSide;
    cfg.step_length_mode = StepLengthMode::HeelToHeel;
    cfg.gaitr_in_leds = 2;  // requires >= 3 consecutive LEDs
    cfg.gaitr_out_leds = 1; // leaves when < 2 consecutive LEDs
    cfg.min_contact_time_ms = 20;
    cfg.min_flight_time_ms = 20;
    cfg.total_leds = 192;
    cfg.led_step_mm = 10.42f;

    LedFilter filter;
    RunningMetricsEngine engine;
    engine.configure(cfg, filter);

    uint64_t t = 0;
    // 2 LEDs blocked (below GaitR_In=2 => >=3 required) must NOT trigger contact
    engine.applyFrameState(makeRleSpanFrame(10, 11, true), 0);
    for (int ms = 0; ms < 50; ++ms) {
        auto s = engine.stepMs(t++);
        CHECK(s.contact == 1);
        CHECK(s.contact_filtered == 0);
    }
    // Step 1 at LEDs 20..40 (heel=20) for 150 ms
    engine.applyFrameState(makeRleSpanFrame(20, 40, true), 0);
    for (int ms = 0; ms < 150; ++ms) (void)engine.stepMs(t++);
    // Flight 100 ms
    engine.applyFrameState(makeRleSpanFrame(0, 0, false), 0);
    for (int ms = 0; ms < 100; ++ms) (void)engine.stepMs(t++);
    // Step 2 at LEDs 100..120 (heel=100 -> delta=80 LEDs = 80 * 1.042 cm = 83.36 cm) for 150 ms
    engine.applyFrameState(makeRleSpanFrame(100, 120, true), 0);
    for (int ms = 0; ms < 150; ++ms) (void)engine.stepMs(t++);
    // Flight 50 ms
    engine.applyFrameState(makeRleSpanFrame(0, 0, false), 0);
    for (int ms = 0; ms < 50; ++ms) (void)engine.stepMs(t++);

    const auto& steps = engine.completedSteps();
    CHECK(steps.size() == 2);
    CHECK(std::fabs(steps[1].step_length_mm - (80.0f * 10.42f)) < 2.0f);
}

void testSampleBufferEventDrivenTo1000Hz() {
    RunningConfig cfg;
    cfg.total_leds = 192;
    LedFilter filter;
    OptoJumpSampleBuffer buf;
    buf.configure(cfg, filter);

    const auto t0 = std::chrono::steady_clock::now();
    buf.start(t0);

    FrameDelivery d0;
    d0.device_time_ms = 0;
    d0.frame.header.raw[1] = 0x0400u; // AckClearTimer
    d0.frame.rxBarStatus.push_back({false, 0});
    d0.frame.rxBarStatus.push_back({true, 10});
    d0.frame.rxBarStatus.push_back({false, 21});
    buf.pushHardwareFrame(d0);

    FrameDelivery d1;
    d1.device_time_ms = 100;
    d1.frame.rxBarStatus.push_back({false, 0});
    buf.pushHardwareFrame(d1);

    std::vector<OptoJumpSample> out;
    CHECK(buf.drainSamples(t0, true, out));
    CHECK(out.size() == 101);
    CHECK(out[0].contact == 1);
    CHECK(out[99].contact == 1);
    CHECK(out[100].contact == 0);
    CHECK(buf.completedStepsSnapshot().size() == 1);
}

void testIrStrobeGlitchRejection() {
    RunningConfig cfg;
    cfg.total_leds = 192;
    cfg.reject_ir_strobe_glitches = true;
    LedFilter filter;

    RunningMetricsEngine engine;
    engine.configure(cfg, filter);

    std::array<uint32_t, 6> empty_mask = {0, 0, 0, 0, 0, 0};
    std::array<uint32_t, 6> full_mask = {0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu};

    // Normal flight at t=0
    engine.applyRawLedMask(empty_mask, 0, 0, 0, 0.0f);
    auto s0 = engine.stepMs(0);
    CHECK(s0.contact == 0);
    CHECK(engine.strobeGlitchFramesRejected() == 0);

    // 1-ms 192-LED IR strobe flash during flight at t=1: rejected, but Raw Led Mask preserved
    engine.applyRawLedMask(full_mask, 0, 0, 0, 0.0f);
    auto s1 = engine.stepMs(1);
    CHECK(s1.contact == 0);
    CHECK(s1.interrupted_led_count == 0);
    CHECK(s1.raw_led_mask[0] == static_cast<int32_t>(0xFFFFFFFFu));
    CHECK(engine.strobeGlitchFramesRejected() == 1);

    // Real foot stance at LEDs 40..64 (25 LEDs, 1 segment) at t=2
    std::array<uint32_t, 6> foot_mask = {0, 0, 0, 0, 0, 0};
    for (int i = 40; i <= 64; ++i) {
        foot_mask[i / 32] |= (1u << (i % 32));
    }
    engine.applyRawLedMask(foot_mask, 0, 0, 0, 0.0f);
    auto s2 = engine.stepMs(2);
    CHECK(s2.contact == 1);
    CHECK(s2.interrupted_led_count == 25);

    // 1-ms 6-segment scattered strobe flash during stance at t=3: holds foot_mask state!
    std::array<uint32_t, 6> scattered_mask = {0, 0, 0, 0, 0, 0};
    for (int seg = 0; seg < 6; ++seg) {
        const int led = seg * 30;
        scattered_mask[led / 32] |= (1u << (led % 32));
    }
    engine.applyRawLedMask(scattered_mask, 0, 0, 0, 0.0f);
    auto s3 = engine.stepMs(3);
    CHECK(s3.contact == 1);
    CHECK(s3.interrupted_led_count == 25);
    CHECK(std::fabs(s3.foot_rear_mm - s2.foot_rear_mm) < 0.01f);
    CHECK(std::fabs(s3.foot_front_mm - s2.foot_front_mm) < 0.01f);
    CHECK(engine.strobeGlitchFramesRejected() == 2);

    // Bounded to <=3 consecutive ms: 4th consecutive full-bar frame passes through
    engine.applyRawLedMask(full_mask, 0, 0, 0, 0.0f);
    (void)engine.stepMs(4); // consecutive=2
    (void)engine.stepMs(5); // consecutive=3
    auto s6 = engine.stepMs(6); // 4th consecutive -> passes through
    CHECK(s6.interrupted_led_count == 192);
}

} // namespace

int main() {
    testCommandFrame();
    testProtoParserSysConfigAndAcq();
    testLedFilter();
    testRunningEngineTreadmillOfficialMetricsAndSubPhases();
    testOvergroundStepLengthAndGaitRFilter();
    testSampleBufferEventDrivenTo1000Hz();
    testIrStrobeGlitchRejection();
    std::cout << "All OptoJump core unit tests PASSED!\n";
    return 0;
}
