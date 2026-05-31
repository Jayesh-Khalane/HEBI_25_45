// =============================================================================
// test_cogging.cpp  |  Test ID: VEL-02
// Cogging velocity profile
//
// What we send:   Constant velocity command at multiple low speeds
// What we log:    actual position, velocity, effort vs time
// What we expect: Velocity ripple periodic with shaft position
//                 FFT peak at cogging frequency = speed * pole_pairs
//
// Speeds tested:  0.05, 0.10, 0.20, 0.50 rad/s  (CW and CCW)
// Duration each: enough for ~3 full shaft rotations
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

// ── Global e-stop hook (Ctrl+C) ───────────────────────────────────────────────
static hebi_test::MotorInterface* g_motor = nullptr;

void signalHandler(int) {
    std::cout << "\n[TEST] Ctrl+C received — stopping.\n";
    if (g_motor) g_motor->safety().triggerEStop(hebi_test::EStopReason::UserRequest);
}

// ── Run one cogging speed run ─────────────────────────────────────────────────
// cmd_vel_rad_s : commanded velocity (positive = CW, negative = CCW)
// rotations     : how many full shaft rotations to capture
static void runSpeed(hebi_test::MotorInterface& motor,
                     double cmd_vel_rad_s,
                     double rotations = 3.0)
{
    if (motor.safety().isEStopped()) return;

    // Duration needed = (2π * rotations) / |velocity|
    double duration_s = (2.0 * M_PI * rotations) / std::abs(cmd_vel_rad_s);

    std::string tag = (cmd_vel_rad_s >= 0 ? "CW_" : "CCW_")
                    + std::to_string(std::abs(cmd_vel_rad_s)).substr(0, 4);

    std::cout << "\n[COGGING] Speed=" << cmd_vel_rad_s
              << " rad/s  Duration=" << std::fixed << std::setprecision(1)
              << duration_s << " s  (" << rotations << " rotations)\n";

    // Open logger
    hebi_test::Logger logger("cogging_" + tag);
    if (!logger.open({"time_s", "pos_rad", "vel_rad_s", "effort_Nm",
                      "cmd_vel_rad_s"})) {
        std::cerr << "[TEST] Failed to open log file.\n";
        return;
    }

    // Console print throttle (~5 Hz)
    int print_every = static_cast<int>(hebi_test::safety::LOOP_HZ / 5.0);
    int cycle = 0;

    auto t_run_start = std::chrono::steady_clock::now();

    while (!motor.safety().isEStopped()) {
        auto t_loop = std::chrono::steady_clock::now();

        double elapsed = std::chrono::duration<double>(
            t_loop - t_run_start).count();

        if (elapsed >= duration_s) break;

        // Send command
        motor.sendVelocity(cmd_vel_rad_s);

        // Read feedback
        if (motor.readFeedback()) {
            logger.log({
                elapsed,
                motor.position(),
                motor.velocity(),
                motor.effort(),
                cmd_vel_rad_s
            });

            if (++cycle % print_every == 0) {
                std::cout << "  t=" << std::fixed << std::setprecision(2)
                          << elapsed << "s"
                          << "  pos=" << std::setprecision(3) << motor.position()
                          << "  vel=" << motor.velocity()
                          << "  eff=" << motor.effort() << "\n";
            }
        }

        // Rate limit
        auto dt = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - t_loop).count();
        double sleep_s = hebi_test::safety::LOOP_DT - dt;
        if (sleep_s > 0)
            std::this_thread::sleep_for(
                std::chrono::duration<double>(sleep_s));
    }

    // Brief stop between runs
    motor.sendZero();
    std::cout << "[COGGING] Run complete. Pausing 2 s before next speed.\n";
    std::this_thread::sleep_for(std::chrono::seconds(2));
}

// ── Main ──────────────────────────────────────────────────────────────────────
int main() {
    std::signal(SIGINT, signalHandler);

    hebi_test::MotorInterface motor;
    g_motor = &motor;

    std::cout << "=== Cogging Velocity Profile Test (VEL-02) ===\n";
    std::cout << "    Safety: vel_limit=±" << hebi_test::safety::VEL_LIMIT_MAX
              << " rad/s  effort_limit=±" << hebi_test::safety::EFFORT_LIMIT_MAX
              << " Nm\n\n";

    if (!motor.connect()) return 1;

    // Speeds to test: CW then CCW for each
    // Keep well within ±2 rad/s safety limit
    std::vector<double> speeds = {0.05, 0.10, 0.20, 0.50};

    for (double spd : speeds) {
        if (motor.safety().isEStopped()) break;
        runSpeed(motor,  spd, 3.0);   // CW

        if (motor.safety().isEStopped()) break;
        runSpeed(motor, -spd, 3.0);   // CCW
    }

    motor.sendZero();

    if (motor.safety().isEStopped()) {
        std::cout << "[TEST] E-stop reason: "
                  << hebi_test::eStopReasonString(motor.safety().eStopReason())
                  << "\n";
    } else {
        std::cout << "\n[TEST] All cogging runs complete.\n";
    }

    std::cout << "[TEST] Velocity clamp count: "
              << motor.safety().velocityClampCount() << "\n";
    std::cout << "[TEST] Effort   clamp count: "
              << motor.safety().effortClampCount()   << "\n";
    std::cout << "[TEST] CSV files saved to: "
              << hebi_test::safety::LOG_DIR << "/\n";

    return motor.safety().isEStopped() ? 1 : 0;
}