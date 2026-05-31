// =============================================================================
// test_friction.cpp  |  Test ID: FRC-01, FRC-02
// Friction identification — Coulomb + viscous + stiction
//
// What we send:   Slow linear velocity ramp  -0.5 → +0.5 → -0.5 rad/s
// What we log:    cmd_vel, actual_vel, effort vs time
// What we expect: effort vs velocity plot shows:
//                   - Coulomb offset (flat region at any nonzero velocity)
//                   - Viscous slope (effort increases linearly with velocity)
//                   - Stiction spike at zero crossing
//                   - Cogging ripple superimposed on the curve
//
// Ramp duration:  20 s total (−0.5 → +0.5 → −0.5)
// =============================================================================

#include "MotorInterface.hpp"
#include "Logger.hpp"
#include "SafetyConfig.hpp"

#include <iostream>
#include <iomanip>
#include <cmath>
#include <csignal>
#include <thread>
#include <chrono>

// ── Ramp parameters ───────────────────────────────────────────────────────────
static constexpr double RAMP_VEL_MAX   =  0.5;   // rad/s — well within ±2 limit
static constexpr double RAMP_VEL_MIN   = -0.5;
static constexpr double RAMP_DURATION  = 20.0;   // seconds for full -0.5→+0.5→-0.5

// ── Global e-stop hook ────────────────────────────────────────────────────────
static hebi_test::MotorInterface* g_motor = nullptr;

void signalHandler(int) {
    std::cout << "\n[TEST] Ctrl+C received — stopping.\n";
    if (g_motor) g_motor->safety().triggerEStop(hebi_test::EStopReason::UserRequest);
}

// ── Compute ramp velocity at time t ──────────────────────────────────────────
// Triangle wave: -0.5 → +0.5 over first half, +0.5 → -0.5 over second half
static double rampVelocity(double t, double duration) {
    double half = duration / 2.0;
    double range = RAMP_VEL_MAX - RAMP_VEL_MIN;   // 1.0

    if (t <= half) {
        // Rising: RAMP_VEL_MIN → RAMP_VEL_MAX
        return RAMP_VEL_MIN + (t / half) * range;
    } else {
        // Falling: RAMP_VEL_MAX → RAMP_VEL_MIN
        return RAMP_VEL_MAX - ((t - half) / half) * range;
    }
}

// ── Main ──────────────────────────────────────────────────────────────────────
int main() {
    std::signal(SIGINT, signalHandler);

    hebi_test::MotorInterface motor;
    g_motor = &motor;

    std::cout << "=== Friction Identification Test (FRC-01) ===\n";
    std::cout << "    Ramp: " << RAMP_VEL_MIN << " → " << RAMP_VEL_MAX
              << " → " << RAMP_VEL_MIN << " rad/s over "
              << RAMP_DURATION << " s\n";
    std::cout << "    Safety: vel_limit=±" << hebi_test::safety::VEL_LIMIT_MAX
              << " rad/s  effort_limit=±" << hebi_test::safety::EFFORT_LIMIT_MAX
              << " Nm\n\n";

    if (!motor.connect()) return 1;

    hebi_test::Logger logger("friction_ramp");
    if (!logger.open({"time_s", "cmd_vel_rad_s", "actual_vel_rad_s",
                      "actual_effort_Nm", "pos_rad"})) {
        std::cerr << "[TEST] Failed to open log file.\n";
        return 1;
    }

    int print_every = static_cast<int>(hebi_test::safety::LOOP_HZ / 5.0);
    int cycle = 0;
    auto t_start = std::chrono::steady_clock::now();

    while (!motor.safety().isEStopped()) {
        auto t_loop = std::chrono::steady_clock::now();
        double t = std::chrono::duration<double>(t_loop - t_start).count();

        if (t >= RAMP_DURATION) break;

        double cmd_vel = rampVelocity(t, RAMP_DURATION);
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
                // Show progress bar for ramp
                int bar = static_cast<int>((t / RAMP_DURATION) * 30);
                std::cout << "  [";
                for (int i = 0; i < 30; ++i) std::cout << (i < bar ? "=" : " ");
                std::cout << "] "
                          << std::fixed << std::setprecision(1)
                          << (t / RAMP_DURATION * 100.0) << "%"
                          << "  cmd=" << std::setprecision(3) << cmd_vel
                          << "  vel=" << motor.velocity()
                          << "  eff=" << motor.effort() << "\r" << std::flush;
            }
        }

        double dt = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - t_loop).count();
        double sleep_s = hebi_test::safety::LOOP_DT - dt;
        if (sleep_s > 0)
            std::this_thread::sleep_for(std::chrono::duration<double>(sleep_s));
    }

    std::cout << "\n";
    motor.sendZero();

    if (motor.safety().isEStopped()) {
        std::cout << "[TEST] E-stop reason: "
                  << hebi_test::eStopReasonString(motor.safety().eStopReason())
                  << "\n";
    } else {
        std::cout << "[TEST] Friction ramp complete.\n";
        std::cout << "[TEST] Plot effort vs actual_vel_rad_s to get friction curve.\n";
        std::cout << "[TEST] Look for:\n"
                  << "         Coulomb offset  = effort at any nonzero velocity\n"
                  << "         Viscous slope   = d(effort)/d(velocity)\n"
                  << "         Stiction spike  = peak effort at zero crossing\n";
    }

    std::cout << "[TEST] CSV saved to: " << hebi_test::safety::LOG_DIR << "/\n";

    return motor.safety().isEStopped() ? 1 : 0;
}