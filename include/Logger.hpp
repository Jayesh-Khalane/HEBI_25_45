#pragma once

// ─────────────────────────────────────────────────────────────────────────────
// Logger.hpp
// Timestamped CSV logger. One Logger instance per test run.
// Creates log/data/<test_name>_YYYYMMDD_HHMMSS.csv automatically.
// ─────────────────────────────────────────────────────────────────────────────

#include <string>
#include <fstream>
#include <vector>
#include <chrono>

namespace hebi_test {

class Logger {
public:
    // test_name becomes part of the filename e.g. "cogging", "friction"
    explicit Logger(const std::string& test_name);
    ~Logger();

    // Must call before any log() call.
    // columns: e.g. {"time_s","pos_rad","vel_rad_s","effort_Nm","cmd_vel"}
    bool open(const std::vector<std::string>& columns);

    // Log one row. Values must match column count from open().
    void log(const std::vector<double>& values);

    // Flush and close the file (also called by destructor).
    void close();

    bool isOpen() const { return file_.is_open(); }
    const std::string& filepath() const { return filepath_; }

    // Elapsed seconds since open() was called — use as the time_s column value
    double elapsedSeconds() const;

private:
    std::string              test_name_;
    std::string              filepath_;
    std::ofstream            file_;
    size_t                   num_columns_{0};
    std::chrono::steady_clock::time_point t_start_;

    static std::string makeTimestamp();
    static bool        ensureDir(const std::string& dir);
};

} // namespace hebi_test