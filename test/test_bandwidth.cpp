// =============================================================================
// test_bandwidth.cpp  |  Test ID: BW-01
// Velocity loop bandwidth — frequency response (Bode plot data)
//
// What we send:   cmd_vel = 0.5 * sin(2π * f * t) at each test frequency
// What we log:    cmd_vel, actual_vel, effort vs time (one CSV per frequency)
// What we expect: At low f: actual amplitude ≈ commanded amplitude (0 dB)
//                 At bandwidth f: actual amplitude = 0.707 × commanded (-3 dB)
//                 Phase lag increases monotonically with frequency
//
// Post-processing (Python/Excel):
//   magnitude_dB = 20 * log10(A_actual / A_cmd)
//   phase_deg    = time_offset_between_peaks * 360 * f
//
// Frequencies:    0.1, 0.5, 1.0, 2.0, 5.0, 10.0 Hz
// Amplitude:      0.5 rad/s (within ±2 rad/s safety limit)
// Cycles each:    5 full cycles per frequency
// =============================================================================

#include "MotorInterface.hpp"
#include "Logger.hpp"
#include "SafetyConfig.hpp"

#include <iostream>
#include <iomanip>
#include <cmath>
#include <vector>
#include <csignal>
#include <thread>
#include <chrono>

// ── Bandwidth test parameters ─────────────────────────────────────────────────
static constexpr double CMD_AMPLITUDE_RAD_S = 0.5;   // well within ±2 limit
static constexpr int    CYCLES_PER_FREQ     = 5;

// ── Global e-stop hook ────────────────────────────────────────────────────────
static hebi_test::MotorInterface* g_motor = nullptr;

void signalHandler(int) {
    std::cout << "\n[TEST] Ctrl+C received — stopping.\n";
    if (g_motor) g_motor->safety().triggerEStop(hebi_test::EStopReason::UserRequest);
}

// ── Run one frequency ─────────────────────────────────────────────────────────
static void runFrequency(hebi_test::MotorInterface& motor, double freq_hz) {
    if (motor.safety().isEStopped()) return;

    double duration_s = CYCLES_PER_FREQ / freq_hz;

    std::cout << "\n[BW] f=" << std::fixed << std::setprecision(1) << freq_hz
              << " Hz  duration=" << duration_s << " s\n";

    // Filename-safe frequency string (e.g. 0.5 Hz → "0p5Hz")
    std::ostringstream tag_ss;
    tag_ss << std::fixed << std::setprecision(1) << freq_hz;
    std::string tag = tag_ss.str();
    std::replace(tag.begin(), tag.end(), '.', 'p');

    hebi_test::Logger logger("bandwidth_" + tag + "Hz");
    if (!logger.open({"time_s", "cmd_vel_rad_s", "actual_vel_rad_s",
                      "actual_effort_Nm", "pos_rad"})) {
        std::cerr << "[TEST] Failed to open log file.\n";
        return;
    }

    int print_every = static_cast<int>(hebi_test::safety::LOOP_HZ / 4.0);
    int cycle = 0;
    auto t_start = std::chrono::steady_clock::now();

    while (!motor.safety().isEStopped()) {
        auto t_loop = std::chrono::steady_clock::now();
        double t = std::chrono::duration<double>(t_loop - t_start).count();

        if (t >= duration_s) break;

        double cmd_vel = CMD_AMPLITUDE_RAD_S * std::sin(2.0 * M_PI * freq_hz * t);
        motor.sendVelocity(cmd_vel);

        if (motor.readFeedback()) {
            logger.log({
                t,
                cmd_vel,
                motor.velocity(),
                motor.effort(),
                motor.position()
            });

            if (++cycle % print_every == 0) {
                double ratio = (std::abs(cmd_vel) > 0.01)
                               ? motor.velocity() / cmd_vel : 0.0;
                std::cout << "  t=" << std::fixed << std::setprecision(2) << t
                          << "s  cmd=" << std::setprecision(3) << cmd_vel
                          << "  actual=" << motor.velocity()
                          << "  ratio=" << std::setprecision(2) << ratio << "\n";
            }
        }

        double dt = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - t_loop).count();
        double sleep_s = hebi_test::safety::LOOP_DT - dt;
        if (sleep_s > 0)
            std::this_thread::sleep_for(std::chrono::duration<double>(sleep_s));
    }

    motor.sendZero();
    std::cout << "[BW] Frequency " << freq_hz << " Hz done. Pausing 2 s.\n";
    std::this_thread::sleep_for(std::chrono::seconds(2));
}

// ── Main ──────────────────────────────────────────────────────────────────────
int main() {
    std::signal(SIGINT, signalHandler);

    hebi_test::MotorInterface motor;
    g_motor = &motor;

    std::cout << "=== Velocity Bandwidth Test (BW-01) ===\n";
    std::cout << "    Amplitude = " << CMD_AMPLITUDE_RAD_S << " rad/s\n";
    std::cout << "    Cycles per frequency = " << CYCLES_PER_FREQ << "\n";
    std::cout << "    Safety: vel_limit=±" << hebi_test::safety::VEL_LIMIT_MAX
              << " rad/s  effort_limit=±" << hebi_test::safety::EFFORT_LIMIT_MAX
              << " Nm\n\n";

    if (!motor.connect()) return 1;

    // Sweep from low to high frequency
    std::vector<double> frequencies = {0.1, 0.5, 1.0, 2.0, 5.0, 10.0};

    for (double f : frequencies) {
        if (motor.safety().isEStopped()) break;
        runFrequency(motor, f);
    }

    motor.sendZero();

    if (motor.safety().isEStopped()) {
        std::cout << "[TEST] E-stop reason: "
                  << hebi_test::eStopReasonString(motor.safety().eStopReason())
                  << "\n";
    } else {
        std::cout << "\n[TEST] All frequency runs complete.\n";
        std::cout << "[TEST] To compute Bode plot from CSVs:\n"
                  << "         For each file: A_actual = (max - min) / 2 of actual_vel\n"
                  << "         magnitude_dB = 20 * log10(A_actual / "
                  << CMD_AMPLITUDE_RAD_S << ")\n"
                  << "         phase_deg = time_offset_between_peaks * 360 * f\n";
    }

    std::cout << "[TEST] CSV files saved to: "
              << hebi_test::safety::LOG_DIR << "/\n";

    return motor.safety().isEStopped() ? 1 : 0;
}