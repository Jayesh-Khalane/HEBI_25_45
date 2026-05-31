#include "SafetyWrapper.hpp"

#include <algorithm>
#include <iostream>
#include <iomanip>

namespace hebi_test {

// ─────────────────────────────────────────────────────────────────────────────

std::string eStopReasonString(EStopReason r) {
    switch (r) {
        case EStopReason::None:                return "None";
        case EStopReason::UserRequest:         return "User request (Ctrl+C)";
        case EStopReason::FeedbackTimeout:     return "Feedback timeout";
        case EStopReason::VelocityOverlimit:   return "Velocity over limit";
        case EStopReason::TemperatureCritical: return "Temperature critical";
        case EStopReason::VoltageLow:          return "Supply voltage low";
        default:                               return "Unknown";
    }
}

// ─────────────────────────────────────────────────────────────────────────────

SafetyWrapper::SafetyWrapper() {
    e_stopped_.store(false);
    e_stop_reason_.store(EStopReason::None);
}

// ── Command sanitisation ─────────────────────────────────────────────────────

double SafetyWrapper::clampVelocity(double cmd) {
    double clamped = std::max(safety::VEL_LIMIT_MIN,
                     std::min(safety::VEL_LIMIT_MAX, cmd));
    if (clamped != cmd) {
        ++vel_clamp_count_;
        std::cout << "[SAFETY] Velocity clamped: requested="
                  << std::fixed << std::setprecision(3) << cmd
                  << " rad/s  →  " << clamped << " rad/s\n";
    }
    return clamped;
}

double SafetyWrapper::clampEffort(double cmd) {
    double clamped = std::max(safety::EFFORT_LIMIT_MIN,
                     std::min(safety::EFFORT_LIMIT_MAX, cmd));
    if (clamped != cmd) {
        ++eff_clamp_count_;
        std::cout << "[SAFETY] Effort clamped: requested="
                  << std::fixed << std::setprecision(3) << cmd
                  << " Nm  →  " << clamped << " Nm\n";
    }
    return clamped;
}

void SafetyWrapper::applyHardwareLimits(hebi::GroupCommand& cmd) {
    // Programs limits directly into the actuator firmware.
    // Call once at startup with sendCommandWithAcknowledgement().
    cmd[0].actuator().velocityLimitMin().set(
        static_cast<float>(safety::VEL_LIMIT_MIN));
    cmd[0].actuator().velocityLimitMax().set(
        static_cast<float>(safety::VEL_LIMIT_MAX));
    cmd[0].actuator().effortLimitMin().set(
        static_cast<float>(safety::EFFORT_LIMIT_MIN));
    cmd[0].actuator().effortLimitMax().set(
        static_cast<float>(safety::EFFORT_LIMIT_MAX));

    std::cout << "[SAFETY] Hardware limits programmed:\n"
              << "         velocity  [" << safety::VEL_LIMIT_MIN
              << ", " << safety::VEL_LIMIT_MAX << "] rad/s\n"
              << "         effort    [" << safety::EFFORT_LIMIT_MIN
              << ", " << safety::EFFORT_LIMIT_MAX << "] Nm\n";
}

// ── Feedback checks ──────────────────────────────────────────────────────────

bool SafetyWrapper::checkFeedback(const hebi::GroupFeedback& fbk) {
    if (e_stopped_.load()) return false;

    // ── Actual velocity check ────────────────────────────────────────────────
    if (fbk[0].actuator().velocity().has()) {
        double vel = fbk[0].actuator().velocity().get();
        if (vel > safety::VEL_LIMIT_MAX * 1.1 ||
            vel < safety::VEL_LIMIT_MIN * 1.1) {
            std::cerr << "[SAFETY] Actual velocity out of bounds: "
                      << vel << " rad/s — triggering e-stop\n";
            triggerEStop(EStopReason::VelocityOverlimit);
            return false;
        }
    }

    // ── Temperature check ────────────────────────────────────────────────────
    if (fbk[0].actuator().motorWindingTemperature().has()) {
        float temp = fbk[0].actuator().motorWindingTemperature().get();
        if (temp > safety::TEMP_WARN_C) {
            std::cerr << "[SAFETY] Winding temperature " << temp
                      << " °C exceeds " << safety::TEMP_WARN_C
                      << " °C — triggering e-stop\n";
            triggerEStop(EStopReason::TemperatureCritical);
            return false;
        }
    }

    // ── Temperature state (firmware enum) ───────────────────────────────────
    if (fbk[0].actuator().temperatureState().has()) {
        auto ts = fbk[0].actuator().temperatureState().get();
        using TS = hebi::Feedback::TemperatureState;
        if (ts == TS::ExceedMaxMotor || ts == TS::ExceedMaxBoard) {
            std::cerr << "[SAFETY] Firmware temperature state critical"
                      << " — triggering e-stop\n";
            triggerEStop(EStopReason::TemperatureCritical);
            return false;
        }
    }

    // ── Voltage check ────────────────────────────────────────────────────────
    if (fbk[0].voltage().has()) {
        float v = fbk[0].voltage().get();
        if (v < safety::VOLTAGE_LOW_V) {
            std::cerr << "[SAFETY] Bus voltage low: " << v
                      << " V — triggering e-stop\n";
            triggerEStop(EStopReason::VoltageLow);
            return false;
        }
    }

    // All good — reset missed-cycle counter
    resetTimeoutCounter();
    return true;
}

bool SafetyWrapper::checkFeedbackTimeout() {
    if (e_stopped_.load()) return false;

    ++missed_cycles_;
    std::cerr << "[SAFETY] Missed feedback cycle "
              << missed_cycles_ << "/" << safety::WATCHDOG_MISS_LIMIT << "\n";

    if (missed_cycles_ >= safety::WATCHDOG_MISS_LIMIT) {
        std::cerr << "[SAFETY] Feedback timeout — triggering e-stop\n";
        triggerEStop(EStopReason::FeedbackTimeout);
        return false;
    }
    return true;
}

void SafetyWrapper::resetTimeoutCounter() {
    missed_cycles_ = 0;
}

// ── E-stop ───────────────────────────────────────────────────────────────────

void SafetyWrapper::triggerEStop(EStopReason reason) {
    // Store reason first, then set flag (atomic ordering)
    e_stop_reason_.store(reason);
    e_stopped_.store(true);
    std::cerr << "[E-STOP] Triggered: " << eStopReasonString(reason) << "\n";
}

bool SafetyWrapper::isEStopped() const {
    return e_stopped_.load();
}

EStopReason SafetyWrapper::eStopReason() const {
    return e_stop_reason_.load();
}

// ── Diagnostics ──────────────────────────────────────────────────────────────

void SafetyWrapper::resetClampCounters() {
    vel_clamp_count_ = 0;
    eff_clamp_count_ = 0;
}

} // namespace hebi_test