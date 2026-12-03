#include "qdevice_optojump/RunningMetricsEngine.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

using namespace qdevice_optojump;

namespace {

std::vector<std::string> splitTab(const std::string& line) {
    std::vector<std::string> out;
    size_t start = 0;
    while (start <= line.size()) {
        const size_t pos = line.find('\t', start);
        if (pos == std::string::npos) {
            out.push_back(line.substr(start));
            break;
        }
        out.push_back(line.substr(start, pos - start));
        start = pos + 1;
    }
    return out;
}

std::string trimCr(std::string s) {
    while (!s.empty() && (s.back() == '\r' || s.back() == '\n')) {
        s.pop_back();
    }
    return s;
}

void printUsage() {
    std::cout
        << "Usage: optojump_reprocess <input_qtm.tsv> [options]\n\n"
        << "Reprocesses a 1000 Hz QTM OptoJump TSV export using the exact same\n"
        << "RunningMetricsEngine as qdevice_optojump.dll and writes a step-by-step CSV.\n\n"
        << "Options:\n"
        << "  --out <path.tsv|.csv>     Output path (default: <input>_steps.tsv)\n"
        << "  --mode <treadmill|overground>  Run mode (default: treadmill)\n"
        << "  --speed <km/h>            Treadmill speed in km/h (default: 10.0)\n"
        << "  --direction <opposite|interface>  Running direction (default: opposite)\n"
        << "  --step-mode <tip2tip|heel2heel|tip2heel|heel2tip>  (default: tip2tip)\n"
        << "  --bars <1|2>              Number of 1m bars (default: auto from raw masks)\n"
        << "  --min-contact <ms>        Minimum contact time ms (default: 20)\n"
        << "  --min-flight <ms>         Minimum flight time ms (default: 20)\n"
        << "  --max-flight <ms>         Maximum flight time ms (default: 2000)\n"
        << "  --min-foot <cm>           Minimum foot length cm (default: 0 = disabled)\n"
        << "  --gaitr-in <leds>         Filter GaitR IN LEDs (default: 0)\n"
        << "  --gaitr-out <leds>        Filter GaitR OUT LEDs (default: 0)\n"
        << "  --foot-flat-tol <leds>    Foot flat tolerance LEDs (default: 1)\n"
        << "  --no-strobe-filter        Disable IR strobe saturation glitch rejection\n"
        << "  --mask <ranges>           Masked LED ranges, e.g. \"66-68,142\"\n";
}

struct Stats {
    int n = 0;
    double mean = 0.0;
    double sd = 0.0;
    double cv_pct = 0.0;
};

Stats computeStats(const std::vector<double>& vals) {
    Stats st;
    st.n = static_cast<int>(vals.size());
    if (st.n == 0) return st;
    double sum = 0.0;
    for (double v : vals) sum += v;
    st.mean = sum / static_cast<double>(st.n);
    if (st.n > 1) {
        double sq = 0.0;
        for (double v : vals) {
            const double d = v - st.mean;
            sq += d * d;
        }
        st.sd = std::sqrt(sq / static_cast<double>(st.n - 1));
    }
    if (std::fabs(st.mean) > 1e-9) {
        st.cv_pct = (st.sd / std::fabs(st.mean)) * 100.0;
    }
    return st;
}

void printStatRow(const char* label, const char* unit, const std::vector<double>& vals, int prec = 3) {
    const auto st = computeStats(vals);
    if (st.n == 0) return;
    std::printf("  %-22s %.*f +/- %.*f %-8s (CV=%5.1f%%, n=%d)\n",
                label, prec, st.mean, prec, st.sd, unit, st.cv_pct, st.n);
}

} // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        printUsage();
        return 1;
    }

    std::string input_path;
    std::string output_path;
    RunningConfig cfg;
    cfg.mode = RunMode::Treadmill;
    cfg.treadmill_speed_kmh = 10.0f;
    cfg.direction = RunDirection::OppositeSide;
    cfg.step_length_mode = StepLengthMode::TipToTip;
    int forced_bars = 0;
    std::string mask_str;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "-h" || arg == "--help") {
            printUsage();
            return 0;
        } else if (arg == "--out" && i + 1 < argc) {
            output_path = argv[++i];
        } else if (arg == "--mode" && i + 1 < argc) {
            const std::string v = argv[++i];
            cfg.mode = (v == "overground") ? RunMode::Overground : RunMode::Treadmill;
        } else if (arg == "--speed" && i + 1 < argc) {
            cfg.treadmill_speed_kmh = static_cast<float>(std::atof(argv[++i]));
        } else if (arg == "--direction" && i + 1 < argc) {
            const std::string v = argv[++i];
            cfg.direction = (v == "interface") ? RunDirection::InterfaceSide : RunDirection::OppositeSide;
        } else if (arg == "--step-mode" && i + 1 < argc) {
            const std::string v = argv[++i];
            if (v == "heel2heel") cfg.step_length_mode = StepLengthMode::HeelToHeel;
            else if (v == "tip2heel") cfg.step_length_mode = StepLengthMode::TipToHeel;
            else if (v == "heel2tip") cfg.step_length_mode = StepLengthMode::HeelToTip;
            else cfg.step_length_mode = StepLengthMode::TipToTip;
        } else if (arg == "--bars" && i + 1 < argc) {
            forced_bars = std::atoi(argv[++i]);
        } else if (arg == "--min-contact" && i + 1 < argc) {
            cfg.min_contact_time_ms = std::atoi(argv[++i]);
        } else if (arg == "--min-flight" && i + 1 < argc) {
            cfg.min_flight_time_ms = std::atoi(argv[++i]);
        } else if (arg == "--max-flight" && i + 1 < argc) {
            cfg.max_flight_time_ms = std::atoi(argv[++i]);
        } else if (arg == "--min-foot" && i + 1 < argc) {
            cfg.min_foot_length_cm = static_cast<float>(std::atof(argv[++i]));
        } else if (arg == "--gaitr-in" && i + 1 < argc) {
            cfg.gaitr_in_leds = std::atoi(argv[++i]);
        } else if (arg == "--gaitr-out" && i + 1 < argc) {
            cfg.gaitr_out_leds = std::atoi(argv[++i]);
        } else if (arg == "--foot-flat-tol" && i + 1 < argc) {
            cfg.foot_flat_tol_leds = std::atoi(argv[++i]);
        } else if (arg == "--no-strobe-filter") {
            cfg.reject_ir_strobe_glitches = false;
        } else if (arg == "--mask" && i + 1 < argc) {
            mask_str = argv[++i];
        } else if (arg[0] != '-' && input_path.empty()) {
            input_path = arg;
        }
    }

    if (input_path.empty()) {
        std::cerr << "[ERROR] Missing input TSV path.\n";
        printUsage();
        return 1;
    }

    if (output_path.empty()) {
        std::filesystem::path p(input_path);
        output_path = (p.parent_path() / (p.stem().string() + "_steps.tsv")).string();
    }

    LedFilter filter;
    if (!filter.parseString(mask_str)) {
        std::cerr << "[ERROR] Invalid --mask syntax: " << mask_str << "\n";
        return 1;
    }

    std::ifstream ifs(input_path);
    if (!ifs.is_open()) {
        std::cerr << "[ERROR] Cannot open input TSV: " << input_path << "\n";
        return 2;
    }

    std::unordered_map<std::string, int> col_idx;
    std::string line;
    bool found_header = false;
    while (std::getline(ifs, line)) {
        line = trimCr(line);
        if (line.rfind("CHANNEL_NAMES\t", 0) == 0) {
            auto parts = splitTab(line);
            for (size_t c = 1; c < parts.size(); ++c) {
                col_idx[parts[c]] = static_cast<int>(c - 1);
            }
            found_header = true;
        } else if (line.rfind("FP_GAIN", 0) == 0) {
            break;
        }
    }

    if (!found_header) {
        std::cerr << "[ERROR] CHANNEL_NAMES header not found in TSV.\n";
        return 3;
    }

    // Check if the first line after FP_GAIN is a QTM 2.0 column header row ("SAMPLE\tTIME\t<Channel>...")
    std::string first_data_line;
    if (std::getline(ifs, line)) {
        line = trimCr(line);
        if (line.rfind("SAMPLE\t", 0) == 0 || line.rfind("TIME\t", 0) == 0) {
            col_idx.clear();
            auto parts = splitTab(line);
            for (size_t c = 0; c < parts.size(); ++c) {
                if (!parts[c].empty() && parts[c] != "SAMPLE" && parts[c] != "TIME") {
                    col_idx[parts[c]] = static_cast<int>(c);
                }
            }
        } else {
            first_data_line = line;
        }
    }

    int mask_cols[6] = {-1, -1, -1, -1, -1, -1};
    for (int w = 0; w < 6; ++w) {
        const std::string range_name = "Raw Led Mask " + std::to_string(w * 32) + "-" + std::to_string(w * 32 + 31);
        const std::string legacy_name = "Raw Led Mask " + std::to_string(w);
        auto it = col_idx.find(range_name);
        if (it == col_idx.end()) it = col_idx.find(legacy_name);
        if (it != col_idx.end()) mask_cols[w] = it->second;
    }
    if (mask_cols[0] < 0) {
        std::cerr << "[ERROR] TSV does not contain 'Raw Led Mask 0-31' (or 'Raw Led Mask 0'). Export with Channel Profile = Full or Raw Only.\n";
        return 4;
    }

    const int col_blue = col_idx.count("Input Blue") ? col_idx["Input Blue"] : -1;
    const int col_green = col_idx.count("Input Green") ? col_idx["Input Green"] : -1;
    const int col_sync_edge = col_idx.count("Sync Edge") ? col_idx["Sync Edge"] : -1;
    int col_sync_us = -1;
    if (col_idx.count("Sync SubMs Offset (us)")) col_sync_us = col_idx["Sync SubMs Offset (us)"];
    else if (col_idx.count("Sync SubMs Offset Us")) col_sync_us = col_idx["Sync SubMs Offset Us"];

    struct RowData {
        std::array<uint32_t, 6> masks{0, 0, 0, 0, 0, 0};
        uint8_t blue = 0;
        uint8_t green = 0;
        uint8_t sync_edge = 0;
        float sync_us = 0.0f;
    };

    std::vector<RowData> rows;
    bool any_bar2_bits = false;

    auto processLine = [&](const std::string& raw_line) {
        const std::string trimmed = trimCr(raw_line);
        if (trimmed.empty()) return;
        auto parts = splitTab(trimmed);
        if (parts.empty()) return;

        RowData r;
        for (int w = 0; w < 6; ++w) {
            if (mask_cols[w] >= 0 && static_cast<size_t>(mask_cols[w]) < parts.size()) {
                // QTM exports int32 channels as decimal floats (e.g. "-2139093504.000000")
                const double dv = std::atof(parts[static_cast<size_t>(mask_cols[w])].c_str());
                const int64_t iv = static_cast<int64_t>(std::llround(dv));
                r.masks[w] = static_cast<uint32_t>(static_cast<int32_t>(iv));
                if (w >= 3 && r.masks[w] != 0u) {
                    any_bar2_bits = true;
                }
            }
        }
        if (col_blue >= 0 && static_cast<size_t>(col_blue) < parts.size()) {
            r.blue = (std::atof(parts[static_cast<size_t>(col_blue)].c_str()) > 0.5) ? 1u : 0u;
        }
        if (col_green >= 0 && static_cast<size_t>(col_green) < parts.size()) {
            r.green = (std::atof(parts[static_cast<size_t>(col_green)].c_str()) > 0.5) ? 1u : 0u;
        }
        if (col_sync_edge >= 0 && static_cast<size_t>(col_sync_edge) < parts.size()) {
            r.sync_edge = (std::atof(parts[static_cast<size_t>(col_sync_edge)].c_str()) > 0.5) ? 1u : 0u;
        }
        if (col_sync_us >= 0 && static_cast<size_t>(col_sync_us) < parts.size()) {
            r.sync_us = static_cast<float>(std::atof(parts[static_cast<size_t>(col_sync_us)].c_str()));
        }
        rows.push_back(r);
    };

    if (!first_data_line.empty()) {
        processLine(first_data_line);
    }
    while (std::getline(ifs, line)) {
        processLine(line);
    }

    const int bars = (forced_bars > 0) ? forced_bars : (any_bar2_bits ? 2 : 1);
    cfg.total_leds = static_cast<uint16_t>(bars * 96);
    cfg.led_step_mm = 10.42f;

    RunningMetricsEngine engine;
    engine.configure(cfg, filter);

    for (uint64_t t = 0; t < rows.size(); ++t) {
        const auto& r = rows[static_cast<size_t>(t)];
        engine.applyRawLedMask(r.masks, r.blue, r.green, r.sync_edge, r.sync_us);
        (void)engine.stepMs(t);
    }

    const auto& steps = engine.completedSteps();

    StepExportMetadata meta;
    meta.device_serial = "TSV-Reprocess";
    meta.bars_count = bars;
    meta.config = cfg;
    meta.masked_leds = mask_str;
    meta.strobe_glitch_frames_rejected = engine.strobeGlitchFramesRejected();
    meta.source_label = std::filesystem::path(input_path).filename().string();

    const std::string ext = std::filesystem::path(output_path).extension().string();
    const char delim = (ext == ".csv" || ext == ".CSV") ? ',' : '\t';
    std::string err;
    if (!writeStepsTable(output_path, steps, meta, delim, &err)) {
        std::cerr << "[ERROR] " << err << "\n";
        return 5;
    }

    std::cout << "=== OptoJump Next Step-by-Step Reprocess ===\n";
    std::cout << "  Input TSV   : " << input_path << " (" << rows.size() << " samples = "
              << std::fixed << std::setprecision(3) << (static_cast<double>(rows.size()) * 0.001) << " s)\n";
    std::cout << "  Output file : " << output_path << "\n";
    std::cout << "  Bars / LEDs : " << bars << " bar(s) / " << cfg.total_leds << " LEDs\n";
    std::cout << "  Strobe filt : " << (cfg.reject_ir_strobe_glitches ? "ON" : "OFF")
              << " (" << engine.strobeGlitchFramesRejected() << " frames rejected)\n";
    std::cout << "  Steps found : " << steps.size() << "\n\n";

    std::vector<double> tc, tf, ts, pace, sl, strl, spd, cp, ff, pp;
    for (const auto& s : steps) {
        if (s.contact_time_s > 0.0f) tc.push_back(s.contact_time_s);
        if (s.flight_time_s > 0.0f) tf.push_back(s.flight_time_s);
        if (s.step_time_s > 0.0f) ts.push_back(s.step_time_s);
        if (s.pace_steps_per_s > 0.0f) pace.push_back(s.pace_steps_per_s);
        if (s.step_length_mm > 0.0f) sl.push_back(s.step_length_mm);
        if (s.stride_length_mm > 0.0f) strl.push_back(s.stride_length_mm);
        if (s.speed_m_s > 0.0f) spd.push_back(s.speed_m_s);
        if (s.contact_phase_s > 0.0f) cp.push_back(s.contact_phase_s);
        if (s.foot_flat_s > 0.0f) ff.push_back(s.foot_flat_s);
        if (s.propulsive_phase_s > 0.0f) pp.push_back(s.propulsive_phase_s);
    }

    printStatRow("Contact Time", "s", tc, 3);
    printStatRow("Flight Time", "s", tf, 3);
    printStatRow("Step Time", "s", ts, 3);
    printStatRow("Pace", "step/s", pace, 2);
    printStatRow("Step Length", "mm", sl, 1);
    printStatRow("Stride Length", "mm", strl, 1);
    printStatRow("Speed", "m/s", spd, 2);
    printStatRow("Contact Phase", "s", cp, 3);
    printStatRow("Foot Flat", "s", ff, 3);
    printStatRow("Propulsive Phase", "s", pp, 3);

    return 0;
}
