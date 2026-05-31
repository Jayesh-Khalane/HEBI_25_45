#pragma once

// ─────────────────────────────────────────────────────────────────────────────
// MotorInterface.hpp
// Single point of contact with the HEBI actuator.
// Flip USE_IMITATION to test without hardware.
// ─────────────────────────────────────────────────────────────────────────────

#include "SafetyConfig.hpp"
#include "SafetyWrapper.hpp"
#include "group.hpp"
#include "group_command.hpp"
#include "group_feedback.hpp"
#include "lookup.hpp"

#include <memory>
#include <string>

namespace hebi_test {

// ── Flip this flag ────────────────────────────────────────────────────────────
//   true  → imitation device (no hardware needed, validate code logic)
//   false → real actuator over Ethernet UDP
constexpr bool USE_IMITATION = true;
// ─────────────────────────────────────────────────────────────────────────────

class MotorInterface {
public:
    MotorInterface();
    ~MotorInterface();

    // Connect to actuator (real or imitation).
    // Returns false if real hardware not found.
    bool connect();

    // Disconnect cleanly — zeros all commands before releasing.
    void disconnect();

    bool isConnected() const { return group_ != nullptr; }

    // ── Per-cycle API ────────────────────────────────────────────────────────

    // Send a velocity command (rad/s). Clamped by SafetyWrapper.
    // Returns false if e-stopped.
    bool sendVelocity(double vel_rad_s);

    // Send an effort command (Nm). Clamped by SafetyWrapper.
    bool sendEffort(double effort_Nm);

    // Send a position command (rad).
    bool sendPosition(double pos_rad);

    // Send zero velocity and zero effort — use for safe stop.
    bool sendZero();

    // Block until feedback arrives (up to timeout_ms).
    // Returns false on timeout or e-stop. Calls checkFeedback() internally.
    bool readFeedback(int timeout_ms = 100);

    // ── Feedback accessors (valid after readFeedback() returns true) ─────────
    double position()    const { return pos_;    }
    double velocity()    const { return vel_;    }
    double effort()      const { return effort_; }
    float  temperature() const { return temp_;   }
    float  voltage()     const { return voltage_;}

    // ── Safety access ────────────────────────────────────────────────────────
    SafetyWrapper& safety() { return safety_; }
    const SafetyWrapper& safety() const { return safety_; }

private:
    SafetyWrapper                  safety_;
    std::shared_ptr<hebi::Group>   group_;
    hebi::GroupCommand             cmd_{1};
    hebi::GroupFeedback            fbk_{1};

    // Last feedback values
    double pos_{0.0};
    double vel_{0.0};
    double effort_{0.0};
    float  temp_{0.0f};
    float  voltage_{0.0f};

    void clearCommand();
};

} // namespace hebi_test