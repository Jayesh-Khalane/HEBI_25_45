#include "Logger.hpp"
#include "SafetyConfig.hpp"

#include <iostream>
#include <iomanip>
#include <sstream>
#include <ctime>
#include <sys/stat.h>

#ifdef _WIN32
#include <direct.h>
#define MKDIR(p) _mkdir(p)
#else
#include <sys/types.h>
#define MKDIR(p) mkdir(p, 0755)
#endif

namespace hebi_test {

Logger::Logger(const std::string& test_name)
    : test_name_(test_name) {}

Logger::~Logger() {
    close();
}

bool Logger::ensureDir(const std::string& dir) {
    // Create each component of log/data/ if it doesn't exist
    std::string path;
    for (char c : dir) {
        path += c;
        if (c == '/' || c == '\\') {
            MKDIR(path.c_str()); // ignore errors (dir may already exist)
        }
    }
    MKDIR(dir.c_str());
    return true;
}

std::string Logger::makeTimestamp() {
    auto now = std::chrono::system_clock::now();
    std::time_t t = std::chrono::system_clock::to_time_t(now);
    std::tm tm{};
#ifdef _WIN32
    localtime_s(&tm, &t);
#else
    localtime_r(&t, &tm);
#endif
    std::ostringstream ss;
    ss << std::put_time(&tm, "%Y%m%d_%H%M%S");
    return ss.str();
}

bool Logger::open(const std::vector<std::string>& columns) {
    if (columns.empty()) {
        std::cerr << "[Logger] No columns specified.\n";
        return false;
    }

    ensureDir(safety::LOG_DIR);

    filepath_ = std::string(safety::LOG_DIR) + "/"
              + test_name_ + "_" + makeTimestamp() + ".csv";

    file_.open(filepath_);
    if (!file_.is_open()) {
        std::cerr << "[Logger] Could not open: " << filepath_ << "\n";
        return false;
    }

    num_columns_ = columns.size();
    for (size_t i = 0; i < columns.size(); ++i) {
        file_ << columns[i];
        if (i + 1 < columns.size()) file_ << ",";
    }
    file_ << "\n";

    t_start_ = std::chrono::steady_clock::now();
    std::cout << "[Logger] Logging to: " << filepath_ << "\n";
    return true;
}

void Logger::log(const std::vector<double>& values) {
    if (!file_.is_open()) return;
    if (values.size() != num_columns_) {
        std::cerr << "[Logger] Column count mismatch: expected "
                  << num_columns_ << " got " << values.size() << "\n";
        return;
    }
    file_ << std::fixed << std::setprecision(6);
    for (size_t i = 0; i < values.size(); ++i) {
        file_ << values[i];
        if (i + 1 < values.size()) file_ << ",";
    }
    file_ << "\n";
}

void Logger::close() {
    if (file_.is_open()) {
        file_.flush();
        file_.close();
        std::cout << "[Logger] Closed: " << filepath_ << "\n";
    }
}

double Logger::elapsedSeconds() const {
    return std::chrono::duration<double>(
        std::chrono::steady_clock::now() - t_start_).count();
}

} // namespace hebi_test