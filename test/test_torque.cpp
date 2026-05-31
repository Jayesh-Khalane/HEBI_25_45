// =============================================================================
// test_torque.cpp  |  Test ID: TRQ-02, TRQ-03
// Sinusoidal + square wave torque tracking
//
// What we send:   effort = A * sin(2π*f*t)  or  A * sign(sin(2π*f*t))
// What we log:    cmd_effort, actual_effort, velocity, position vs time
// What we expect: Actual effort tracks command with small phase lag at low f,
//                 increasing lag and amplitude rolloff at higher f
//
// Amplitude A:    Set TORQUE_AMPLITUDE_NM below after running PWR-03.
//                 Default is conservative 0.3 Nm — adjust once you know
//                 the no-load spin torque from the friction test.
//
// Frequencies:    0.5, 1.0, 2.0, 5.0 Hz
// Duration each:  5 full cycles per frequency
// =============================================================================

#include "MotorInterface.hpp"
#include "Logger.hpp"
#include "SafetyConfig.hpp"

#include <iostream>
#include <iomanip>
#include <cmath>
#include <vector>
#include <string>
#include <csignal>
#include <thread>
#include <chrono>

// ── Torque test amplitude ─────────────────────────────────────────────────────
// Set this to the no-load spin torque measured in PWR-03 (effort value at
// constant 0.5 rad/s). Conservative default until that test is done.
static constexpr double TORQUE_AMPLITUDE_NM = 0.3;

// Waveform types
enum class Waveform { SINE, SQUARE };

// ── Global e-stop hook ────────────────────────────────────────────────────────
static hebi_test::MotorInterface* g_motor = nullptr;

void signalHandler(int) {
    std::cout << "\n[TEST] Ctrl+C received — stopping.\n";
    if (g_motor) g_motor->safety().triggerEStop(hebi_test::EStopReason::UserRequest);
}

// ── Run one waveform at one frequency ─────────────────────────────────────────
static void runWaveform(hebi_test::MotorInterface& motor,
                        Waveform wave,
                        double freq_hz,
                        double amplitude_Nm,
                        int cycles = 5)
{
    if (motor.safety().isEStopped()) return;

    double duration_s = cycles / freq_hz;
    std::string wave_str = (wave == Waveform::SINE) ? "sine" : "square";

    std::cout << "\n[TORQUE] " << wave_str
              << "  f=" << freq_hz << " Hz"
              << "  A=" << amplitude_Nm << " Nm"
              << "  duration=" << std::fixed << std::setprecision(1)
              << duration_s << " s\n";

    std::string tag = wave_str + "_"
                    + std::to_string(static_cast<int>(freq_hz * 10)) + "dHz";
    hebi_test::Logger logger("torque_" + tag);
    if (!logger.open({"time_s", "cmd_effort_Nm", "actual_effort_Nm",
                      "vel_rad_s", "pos_rad"})) {
        std::cerr << "[TEST] Failed to open log file.\n";
        return;
    }

    int print_every = static_cast<int>(hebi_test::safety::LOOP_HZ / 5.0);
    int cycle = 0;
    auto t_start = std::chrono::steady_clock::now();

    while (!motor.safety().isEStopped()) {
        auto t_loop = std::chrono::steady_clock::now();
        double t = std::chrono::duration<double>(t_loop - t_start).count();

        if (t >= duration_s) break;

        // Compute command
        double sine_val = std::sin(2.0 * M_PI * freq_hz * t);
        double cmd_effort = amplitude_Nm * (
            (wave == Waveform::SINE)
            ? sine_val
            : (sine_val >= 0.0 ? 1.0 : -1.0)
        );

        motor.sendEffort(cmd_effort);

        if (motor.readFeedback()) {
            logger.log({
                t,
                cmd_effort,
                motor.effort(),
                motor.velocity(),
                motor.position()
            });

            if (++cycle % print_every == 0) {
                std::cout << "  t=" << std::fixed << std::setprecision(2) << t
                          << "s  cmd=" << std::setprecision(3) << cmd_effort
                          << "  actual=" << motor.effort()
                          << "  vel=" << motor.velocity() << "\n";
            }
        }

        double dt = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - t_loop).count();
        double sleep_s = hebi_test::safety::LOOP_DT - dt;
        if (sleep_s > 0)
            std::this_thread::sleep_for(std::chrono::duration<double>(sleep_s));
    }

    motor.sendZero();
    std::cout << "[TORQUE] Run complete. Pausing 2 s.\n";
    std::this_thread::sleep_for(std::chrono::seconds(2));
}

// ── Main ──────────────────────────────────────────────────────────────────────
int main() {
    std::signal(SIGINT, signalHandler);

    hebi_test::MotorInterface motor;
    g_motor = &motor;

    std::cout << "=== Torque Tracking Test (TRQ-02, TRQ-03) ===\n";
    std::cout << "    Amplitude = " << TORQUE_AMPLITUDE_NM << " Nm\n";
    std::cout << "    Safety: vel_limit=±" << hebi_test::safety::VEL_LIMIT_MAX
              << " rad/s  effort_limit=±" << hebi_test::safety::EFFORT_LIMIT_MAX
              << " Nm\n\n";

    if (!motor.connect()) return 1;

    std::vector<double> frequencies = {0.5, 1.0, 2.0, 5.0};

    // ── Sine wave runs ────────────────────────────────────────────────────────
    std::cout << "\n--- Sinusoidal torque (TRQ-02) ---\n";
    for (double f : frequencies) {
        if (motor.safety().isEStopped()) break;
        runWaveform(motor, Waveform::SINE, f, TORQUE_AMPLITUDE_NM, 5);
    }

    // ── Square wave runs ──────────────────────────────────────────────────────
    std::cout << "\n--- Square wave torque (TRQ-03) ---\n";
    for (double f : frequencies) {
        if (motor.safety().isEStopped()) break;
        runWaveform(motor, Waveform::SQUARE, f, TORQUE_AMPLITUDE_NM, 5);
    }

    motor.sendZero();

    if (motor.safety().isEStopped()) {
        std::cout << "[TEST] E-stop reason: "
                  << hebi_test::eStopReasonString(motor.safety().eStopReason())
                  << "\n";
    } else {
        std::cout << "\n[TEST] All torque runs complete.\n";
    }

    std::cout << "[TEST] Velocity clamp count: "
              << motor.safety().velocityClampCount() << "\n";
    std::cout << "[TEST] CSV files saved to: "
              << hebi_test::safety::LOG_DIR << "/\n";

    return motor.safety().isEStopped() ? 1 : 0;
}