#pragma once

// ─────────────────────────────────────────────────────────────────────────────
// SafetyWrapper.hpp
// Wraps every command going out and every feedback coming in.
// Nothing reaches the motor without passing through this class.
// ─────────────────────────────────────────────────────────────────────────────

#include "SafetyConfig.hpp"
#include "group_command.hpp"
#include "group_feedback.hpp"
#include "feedback.hpp"

#include <string>
#include <atomic>

namespace hebi_test {

// Reason an e-stop was triggered — useful for logging
enum class EStopReason {
    None,
    UserRequest,        // Ctrl+C
    FeedbackTimeout,    // missed too many cycles
    VelocityOverlimit,  // actual velocity exceeded limit (should never happen
                        // if clamp works, but we check anyway)
    TemperatureCritical,
    VoltageLow,
};

std::string eStopReasonString(EStopReason r);

class SafetyWrapper {
public:
    SafetyWrapper();

    // ── Command sanitisation ─────────────────────────────────────────────────

    // Clamp a velocity command to [VEL_LIMIT_MIN, VEL_LIMIT_MAX].
    // Returns the clamped value. Logs a warning if clamping occurred.
    double clampVelocity(double cmd_rad_s);

    // Clamp an effort command to [EFFORT_LIMIT_MIN, EFFORT_LIMIT_MAX].
    double clampEffort(double cmd_Nm);

    // Apply hardware limits once into a GroupCommand (call at startup only).
    // Programs velocityLimitMin/Max and effortLimitMin/Max into the actuator.
    void applyHardwareLimits(hebi::GroupCommand& cmd);

    // ── Feedback checks ──────────────────────────────────────────────────────

    // Call every cycle after getNextFeedback() returns true.
    // Returns false and sets e-stop if any limit is violated.
    bool checkFeedback(const hebi::GroupFeedback& fbk);

    // Call every cycle when getNextFeedback() returns false (missed packet).
    // Returns false and triggers e-stop after WATCHDOG_MISS_LIMIT misses.
    bool checkFeedbackTimeout();

    // Reset the missed-cycle counter (call when feedback resumes).
    void resetTimeoutCounter();

    // ── E-stop ───────────────────────────────────────────────────────────────

    // Trigger a software e-stop from any thread (e.g. signal handler).
    void triggerEStop(EStopReason reason = EStopReason::UserRequest);

    // True if e-stop is active.
    bool isEStopped() const;

    // The reason for the most recent e-stop.
    EStopReason eStopReason() const;

    // ── Diagnostics ──────────────────────────────────────────────────────────

    // How many times clampVelocity fired since last reset.
    int velocityClampCount() const { return vel_clamp_count_; }

    // How many times clampEffort fired since last reset.
    int effortClampCount()   const { return eff_clamp_count_; }

    void resetClampCounters();

private:
    std::atomic<bool>       e_stopped_{false};
    std::atomic<EStopReason> e_stop_reason_{EStopReason::None};
    int                     missed_cycles_{0};
    int                     vel_clamp_count_{0};
    int                     eff_clamp_count_{0};
};

} // namespace hebi_test