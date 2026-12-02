#include "qdevice_optojump/OptoJumpFtdiClient.hpp"
#include "qdevice_optojump/OptoJumpSampleBuffer.hpp"

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

using namespace qdevice_optojump;

int main(int argc, char** argv) {
    int duration_sec = 10;
    float speed_kmh = 10.0f;
    bool dump_raw = false;
    bool auto_mask = false;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--duration" && i + 1 < argc) {
            duration_sec = std::atoi(argv[++i]);
        } else if (arg == "--speed" && i + 1 < argc) {
            speed_kmh = static_cast<float>(std::atof(argv[++i]));
        } else if (arg == "--raw") {
            dump_raw = true;
        } else if (arg == "--automask") {
            auto_mask = true;
        }
    }

    std::cout << "=== OptoJump Next USB Diagnostic Tool ===\n";
    std::string err;
    if (!OptoJumpFtdiClient::isFtdiDriverAvailable(&err)) {
        std::cerr << "[ERROR] " << err << "\n";
        return 1;
    }
    std::cout << "[OK] ftd2xx.dll (64-bit) loaded.\n";

    std::cout << "Scanning FTDI USB devices...\n";
    const auto devices = OptoJumpFtdiClient::discoverDevices(&err);
    if (devices.empty()) {
        std::cout << "[INFO] No OptoJump Next bars detected." << (err.empty() ? "" : (" (" + err + ")")) << "\n";
        return 0;
    }

    for (size_t i = 0; i < devices.size(); ++i) {
        const auto& d = devices[i];
        std::cout << "  [" << i << "] Serial=" << d.serial_number
                  << " Desc=\"" << d.description << "\""
                  << " VID:PID=0x" << std::hex << d.vid_pid << std::dec
                  << " Bars=" << static_cast<int>(d.num_rx_devices)
                  << " (X=" << static_cast<int>(d.bars_x) << ", Y=" << static_cast<int>(d.bars_y) << ")"
                  << " TotalLEDs=" << d.totalLeds()
                  << " Res=" << d.ledStepMm() << "mm"
                  << " FW=PIC:" << d.fw_pic << "/Logic:" << d.fw_logic << "\n";
    }

    const auto& target = devices[0];
    OptoJumpFtdiClient client;
    if (!client.connect(target.serial_number, &err)) {
        std::cerr << "[ERROR] Connect failed: " << err << "\n";
        return 2;
    }
    client.requestSystemConfig(700, &err);

    RunningConfig cfg;
    cfg.mode = RunMode::Treadmill;
    cfg.treadmill_speed_kmh = speed_kmh;
    cfg.total_leds = target.totalLeds();
    cfg.led_step_mm = target.ledStepMm();

    OptoJumpSampleBuffer buffer;
    LedFilter filter;
    buffer.configure(cfg, filter);

    std::atomic<uint64_t> hw_frames{0};
    std::atomic<uint64_t> led_events{0};
    std::atomic<uint64_t> ext_events{0};

    client.setFrameCallback([&](const FrameDelivery& del) {
        hw_frames.fetch_add(1);
        led_events.fetch_add(del.frame.rxBarStatus.size());
        ext_events.fetch_add(del.frame.externalEvents.size());
        if (dump_raw) {
            std::printf("  [RAW] dev_t=%llums H0=0x%04X H1=0x%04X EOF=0x%04X (FC=%d SRAM=%d) tc=%u clr=%d leds=%zu ext=%zu\n",
                        static_cast<unsigned long long>(del.device_time_ms),
                        del.frame.header.raw[0],
                        del.frame.header.raw[1],
                        del.frame.eof.raw,
                        del.frame.eof.frameCounter(),
                        del.frame.eof.sramFillLevel(),
                        del.frame.header.timeCounterMs(),
                        del.frame.header.ackClearTimer() ? 1 : 0,
                        del.frame.rxBarStatus.size(),
                        del.frame.externalEvents.size());
            for (const auto& r : del.frame.rxBarStatus) {
                std::printf("        LED pos=%u interrupted=%d\n", r.position, r.interrupted ? 1 : 0);
            }
        }
        buffer.pushHardwareFrame(del);
    });

    if (auto_mask) {
        if (client.startAcquisition(&err)) {
            std::this_thread::sleep_for(std::chrono::milliseconds(300));
            client.stopAcquisition(&err);
            const auto blocked = buffer.currentlyInterruptedLeds();
            for (uint16_t led : blocked) {
                filter.addRange(led, led);
            }
            if (!blocked.empty()) {
                std::cout << "[Auto-Mask] Masked permanently blocked LEDs: " << filter.toString() << "\n";
            } else {
                std::cout << "[Auto-Mask] No blocked LEDs detected.\n";
            }
            buffer.configure(cfg, filter);
            hw_frames.store(0);
            led_events.store(0);
            ext_events.store(0);
        }
    }

    const auto t0 = std::chrono::steady_clock::now();
    buffer.start(t0);
    if (!client.startAcquisition(&err)) {
        std::cerr << "[ERROR] StartAcquisition failed: " << err << "\n";
        return 3;
    }

    std::cout << "\nStreaming for " << duration_sec << " seconds (Speed=" << speed_kmh
              << " km/h)...\n";
    std::cout << "Interrupt some LEDs or pulse Green/Blue jack to test live output!\n\n";

    uint64_t total_samples = 0;
    int32_t last_step_printed = 0;
    uint8_t last_contact_printed = 0;
    int32_t last_count_printed = 0;

    for (int sec = 0; sec < duration_sec * 10; ++sec) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        std::vector<OptoJumpSample> batch;
        buffer.drainSamples(std::chrono::steady_clock::now(), false, batch);
        total_samples += batch.size();

        for (const auto& s : batch) {
            if (s.sync_edge) {
                std::printf("  [SYNC] t=%llums Blue=%u Green=%u subMs=%.1fus\n",
                            static_cast<unsigned long long>(s.sample_index),
                            s.input_blue, s.input_green, s.sync_sub_ms_us);
            }
            if (s.contact != last_contact_printed || s.interrupted_led_count != last_count_printed) {
                std::printf("  [LED]  t=%llums Contact=%u Count=%d Seg=%d Rear=%.1fmm Front=%.1fmm Len=%.1fmm\n",
                            static_cast<unsigned long long>(s.sample_index),
                            s.contact, s.interrupted_led_count, s.active_segments,
                            s.foot_rear_mm, s.foot_front_mm, s.foot_contact_length_mm);
                last_contact_printed = s.contact;
                last_count_printed = s.interrupted_led_count;
            }
            if (s.step_counter != last_step_printed) {
                std::printf("  [STEP #%d] TCont=%.3fs TFlight=%.3fs StepTime=%.3fs Pace=%.2fstep/s Step=%.1fmm Stride=%.1fmm Speed=%.2fm/s\n",
                            s.step_counter, s.contact_time_s, s.flight_time_s, s.step_time_s,
                            s.pace_steps_per_s, s.step_length_mm, s.stride_length_mm, s.speed_m_s);
                last_step_printed = s.step_counter;
            }
        }
    }

    client.stopAcquisition(&err);
    buffer.stop();
    client.disconnect();

    std::cout << "\n=== Summary ===\n";
    std::cout << "  HW frames received : " << hw_frames.load() << "\n";
    std::cout << "  HW frames dropped  : " << client.totalFramesDropped() << "\n";
    std::cout << "  LED status events  : " << led_events.load() << "\n";
    std::cout << "  External jack evts : " << ext_events.load() << "\n";
    std::cout << "  1000 Hz samples    : " << total_samples << "\n";
    std::cout << "  Last SRAM fill     : " << client.lastSramFillLevel() << "/127\n";
    return 0;
}
