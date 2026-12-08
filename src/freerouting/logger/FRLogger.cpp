#include "freerouting/logger/FRLogger.hpp"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <iostream>
#include <map>
#include <mutex>

namespace freerouting::logger {

namespace {
bool g_enabled = true;
LogLevel g_level = LogLevel::Info;
std::mutex g_mutex;

void write(LogLevel lvl, const char* tag, const std::string& msg) {
  if (!g_enabled || lvl < g_level) return;
  std::lock_guard<std::mutex> lock(g_mutex);
  std::cerr << '[' << tag << "] " << msg << '\n';
}
}  // namespace

bool FRLogger::granularTraceEnabled = false;

void FRLogger::setEnabled(bool value) { g_enabled = value; }
void FRLogger::setLevel(LogLevel level) { g_level = level; }
LogLevel FRLogger::level() { return g_level; }

void FRLogger::info(const std::string& msg) { write(LogLevel::Info, "INFO", msg); }
void FRLogger::warn(const std::string& msg) { write(LogLevel::Warn, "WARN", msg); }
void FRLogger::debug(const std::string& msg) { write(LogLevel::Debug, "DEBUG", msg); }
void FRLogger::trace(const std::string& msg) { write(LogLevel::Trace, "TRACE", msg); }

void FRLogger::error(const std::string& msg, const std::exception* exception) {
  if (exception != nullptr) {
    write(LogLevel::Error, "ERROR", msg + ": " + exception->what());
  } else {
    write(LogLevel::Error, "ERROR", msg);
  }
}

bool FRLogger::isTraceEnabled() { return g_enabled && g_level <= LogLevel::Trace; }

bool FRLogger::isGranularTraceActive() { return isTraceEnabled() && granularTraceEnabled; }

bool FRLogger::trace(const std::string& method, const std::string& operation,
                     const std::string& message, const std::string& impactedItems) {
  if (!isTraceEnabled()) return false;
  write(LogLevel::Trace, "TRACE",
        method + " | " + operation + " | " + message + " | " + impactedItems);
  return true;
}

void FRLogger::disableLogging() { g_enabled = false; }

namespace {
std::mutex perfMutex;
std::map<std::string, std::chrono::steady_clock::time_point>& perfData() {
  static std::map<std::string, std::chrono::steady_clock::time_point> data;
  return data;
}
std::string formatTwoDecimals(double value) {
  char buffer[64];
  std::snprintf(buffer, sizeof(buffer), "%.2f", value);
  std::string result = buffer;
  // DecimalFormat prints no minus sign for a value that rounds to zero ("-0.00" -> "-0.00" in
  // Java only for negative zero input); keep the C formatting otherwise.
  return result;
}
}  // namespace

std::string FRLogger::formatFloat(double value) { return formatTwoDecimals(value); }

std::string FRLogger::formatSignedFloat(double value) {
  std::string text = formatTwoDecimals(std::abs(value));
  return (value < 0 || std::signbit(value) ? "-" : "+") + text;
}

std::string FRLogger::formatDuration(double totalSeconds) {
  double seconds = totalSeconds;
  double minutes = seconds / 60.0;
  double hours = minutes / 60.0;
  hours = std::floor(hours);
  minutes = std::floor(std::fmod(minutes, 60.0));
  seconds = std::fmod(seconds, 60.0);
  std::string hoursText =
      hours > 0 ? std::to_string(static_cast<int>(hours)) + (hours == 1 ? " hour " : " hours ") : "";
  std::string minutesText =
      minutes > 0 ? std::to_string(static_cast<int>(minutes)) + (minutes == 1 ? " minute " : " minutes ") : "";
  return hoursText + minutesText + formatFloat(seconds) + " seconds";
}

std::string FRLogger::formatScore(float score, int incomplete, int violations) {
  return formatFloat(score) + " (" + std::to_string(incomplete) + " unrouted and " + std::to_string(violations) +
         (violations == 1 ? " violation" : " violations") + ")";
}

void FRLogger::traceEntry(const std::string& perfId) {
  std::lock_guard<std::mutex> lock(perfMutex);
  perfData()[perfId] = std::chrono::steady_clock::now();
}

double FRLogger::traceExit(const std::string& perfId) {
  long long elapsedMillis = 0;
  {
    std::lock_guard<std::mutex> lock(perfMutex);
    auto it = perfData().find(perfId);
    if (it != perfData().end()) {
      elapsedMillis = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() -
                                                                            it->second)
                          .count();
      perfData().erase(it);
    }
  }
  if (elapsedMillis < 0) elapsedMillis = 0;
  double seconds = static_cast<double>(elapsedMillis) / 1000.0;
  trace("Method '" + perfId + "' was performed in " + formatDuration(seconds) + ".");
  return seconds;
}

}  // namespace freerouting::logger
