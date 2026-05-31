#include "MotorInterface.hpp"

#include <iostream>
#include <thread>
#include <chrono>

namespace hebi_test {

MotorInterface::MotorInterface() {}

MotorInterface::~MotorInterface() {
    disconnect();
}

bool MotorInterface::connect() {
    if (USE_IMITATION) {
        group_ = hebi::Group::createImitation(1);
        std::cout << "[MotorInterface] Using IMITATION device (no hardware).\n";
    } else {
        std::cout << "[MotorInterface] Searching for "
                  << safety::HEBI_FAMILY << "/" << safety::HEBI_NAME
                  << " on network...\n";
        hebi::Lookup lookup;
        std::this_thread::sleep_for(std::chrono::seconds(2));
        group_ = lookup.getGroupFromNames(
            {safety::HEBI_FAMILY}, {safety::HEBI_NAME});

        if (!group_) {
            std::cerr << "[MotorInterface] Actuator not found. "
                      << "Check family/name in SafetyConfig.hpp "
                      << "and verify HEBI Scope can see the module.\n";
            return false;
        }
        std::cout << "[MotorInterface] Connected to real actuator.\n";
    }

    // Feedback rate
    group_->setFeedbackFrequencyHz(static_cast<float>(safety::LOOP_HZ));

    // Command lifetime watchdog — motor stops if we go silent
    group_->setCommandLifetimeMs(safety::CMD_LIFETIME_MS);

    // Program hardware limits once (ignored by imitation device but harmless)
    safety_.applyHardwareLimits(cmd_);
    group_->sendCommandWithAcknowledgement(cmd_);

    // Clear the limit fields so they don't re-send every cycle
    cmd_[0].actuator().velocityLimitMin().clear();
    cmd_[0].actuator().velocityLimitMax().clear();
    cmd_[0].actuator().effortLimitMin().clear();
    cmd_[0].actuator().effortLimitMax().clear();

    std::cout << "[MotorInterface] Ready. CommandLifetime="
              << safety::CMD_LIFETIME_MS << " ms  FeedbackHz="
              << safety::LOOP_HZ << "\n";
    return true;
}

void MotorInterface::disconnect() {
    if (!group_) return;
    sendZero();
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    group_.reset();
    std::cout << "[MotorInterface] Disconnected.\n";
}

// ── Command helpers ──────────────────────────────────────────────────────────

void MotorInterface::clearCommand() {
    cmd_[0].actuator().velocity().clear();
    cmd_[0].actuator().effort().clear();
    cmd_[0].actuator().position().clear();
}

bool MotorInterface::sendVelocity(double vel_rad_s) {
    if (safety_.isEStopped() || !group_) return false;
    clearCommand();
    cmd_[0].actuator().velocity().set(
        static_cast<float>(safety_.clampVelocity(vel_rad_s)));
    group_->sendCommand(cmd_);
    return true;
}

bool MotorInterface::sendEffort(double effort_Nm) {
    if (safety_.isEStopped() || !group_) return false;
    clearCommand();
    cmd_[0].actuator().effort().set(
        static_cast<float>(safety_.clampEffort(effort_Nm)));
    group_->sendCommand(cmd_);
    return true;
}

bool MotorInterface::sendPosition(double pos_rad) {
    if (safety_.isEStopped() || !group_) return false;
    clearCommand();
    cmd_[0].actuator().position().set(static_cast<float>(pos_rad));
    group_->sendCommand(cmd_);
    return true;
}

bool MotorInterface::sendZero() {
    if (!group_) return false;
    clearCommand();
    cmd_[0].actuator().velocity().set(0.0f);
    cmd_[0].actuator().effort().set(0.0f);
    group_->sendCommand(cmd_);
    return true;
}

// ── Feedback ─────────────────────────────────────────────────────────────────

bool MotorInterface::readFeedback(int timeout_ms) {
    if (safety_.isEStopped() || !group_) return false;

    if (!group_->getNextFeedback(fbk_, timeout_ms)) {
        return safety_.checkFeedbackTimeout();
    }

    // Extract values (check has() for imitation which may return empty fields)
    pos_    = fbk_[0].actuator().position().has()
              ? static_cast<double>(fbk_[0].actuator().position().get()) : pos_;
    vel_    = fbk_[0].actuator().velocity().has()
              ? static_cast<double>(fbk_[0].actuator().velocity().get()) : vel_;
    effort_ = fbk_[0].actuator().effort().has()
              ? static_cast<double>(fbk_[0].actuator().effort().get()) : effort_;
    temp_   = fbk_[0].actuator().motorWindingTemperature().has()
              ? fbk_[0].actuator().motorWindingTemperature().get() : temp_;
    voltage_= fbk_[0].voltage().has()
              ? fbk_[0].voltage().get() : voltage_;

    return safety_.checkFeedback(fbk_);
}

} // namespace hebi_test