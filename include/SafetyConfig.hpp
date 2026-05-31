#pragma once

// ─────────────────────────────────────────────────────────────────────────────
// SafetyConfig.hpp
// All safety limits in one place. Change values here only — never hardcode
// limits anywhere else in the codebase.
// ─────────────────────────────────────────────────────────────────────────────

namespace hebi_test {
namespace safety {

// Velocity limits (rad/s)
constexpr double VEL_LIMIT_MAX       =  2.0;
constexpr double VEL_LIMIT_MIN       = -2.0;

// Effort limits (Nm)
// Set conservatively. Will be updated after PWR-03 (no-load spin test).
constexpr double EFFORT_LIMIT_MAX    =  2.0;
constexpr double EFFORT_LIMIT_MIN    = -2.0;

// Command lifetime: motor stops if no command arrives within this window (ms).
// This is the primary hardware watchdog — set it at startup.
constexpr int    CMD_LIFETIME_MS     = 150;

// Feedback loop rate
constexpr double LOOP_HZ             = 100.0;
constexpr double LOOP_DT             = 1.0 / LOOP_HZ;

// Feedback watchdog: how many consecutive missed feedback cycles before e-stop
constexpr int    WATCHDOG_MISS_LIMIT = 3;

// Temperature alert threshold (degrees C) — firmware has its own hard limit
// above this, but we want a software-level early warning
constexpr float  TEMP_WARN_C         = 60.0f;

// Supply voltage sag warning (V)
constexpr float  VOLTAGE_LOW_V       = 27.0f;

// Actuator identity — change to match your HEBI Scope config
constexpr const char* HEBI_FAMILY    = "HEBI";
constexpr const char* HEBI_NAME      = "J1_base";

// Log output directory (relative to working directory)
constexpr const char* LOG_DIR        = "log/data";

} // namespace safety
} // namespace hebi_test