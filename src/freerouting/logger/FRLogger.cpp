#include "freerouting/logger/FRLogger.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <iostream>
#include <atomic>
#include <map>
#include <mutex>
#include <vector>

namespace freerouting::logger {

namespace {
bool g_enabled = true;
LogLevel g_level = LogLevel::Info;
std::mutex g_mutex;

/// Local time as "yyyy-MM-dd HH:mm:ss.SSS" (log4j2 %d{yyyy-MM-dd HH:mm:ss.SSS}).
std::string timestamp() {
  auto now = std::chrono::system_clock::now();
  std::time_t seconds = std::chrono::system_clock::to_time_t(now);
  long long millis =
      std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()).count() % 1000;
  std::tm local{};
#ifdef _WIN32
  localtime_s(&local, &seconds);
#else
  localtime_r(&seconds, &local);
#endif
  char buffer[48];
  std::snprintf(buffer, sizeof(buffer), "%04d-%02d-%02d %02d:%02d:%02d.%03lld", local.tm_year + 1900,
                local.tm_mon + 1, local.tm_mday, local.tm_hour, local.tm_min, local.tm_sec, millis);
  return buffer;
}

struct SinkEntry {
  int id;
  LogLevel minLevel;
  LogSink sink;
};
std::mutex g_sinkMutex;
std::vector<SinkEntry> g_sinks;
int g_nextSinkId = 1;
std::atomic<int> g_sinkMinLevel{static_cast<int>(LogLevel::Off)};  // lowest minLevel of the sinks
thread_local std::string t_context;

void updateSinkMinLevel() {
  int lowest = static_cast<int>(LogLevel::Off);
  for (const SinkEntry& e : g_sinks) lowest = std::min(lowest, static_cast<int>(e.minLevel));
  g_sinkMinLevel = lowest;
}

/// Same layout as the Java log4j2 console appender: "%d{yyyy-MM-dd HH:mm:ss.SSS} %-6level %msg%n".
void write(LogLevel lvl, const char* tag, const std::string& msg) {
  if (!g_enabled) return;
  bool toConsole = lvl >= g_level;
  bool toSinks = static_cast<int>(lvl) >= g_sinkMinLevel.load(std::memory_order_relaxed);
  if (!toConsole && !toSinks) return;
  std::string stamp = timestamp();
  if (toConsole) {
    char level[8];
    std::snprintf(level, sizeof(level), "%-6s", tag);
    std::lock_guard<std::mutex> lock(g_mutex);
    std::cerr << stamp << ' ' << level << ' ' << msg << '\n';
  }
  if (toSinks) {
    LogRecord record{stamp, lvl, msg, t_context};
    std::lock_guard<std::mutex> lock(g_sinkMutex);
    for (const SinkEntry& e : g_sinks) {
      if (lvl >= e.minLevel) e.sink(record);
    }
  }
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

int FRLogger::addSink(LogSink sink, LogLevel minLevel) {
  std::lock_guard<std::mutex> lock(g_sinkMutex);
  int id = g_nextSinkId++;
  g_sinks.push_back({id, minLevel, std::move(sink)});
  updateSinkMinLevel();
  return id;
}

void FRLogger::removeSink(int id) {
  std::lock_guard<std::mutex> lock(g_sinkMutex);
  g_sinks.erase(std::remove_if(g_sinks.begin(), g_sinks.end(), [id](const SinkEntry& e) { return e.id == id; }),
                g_sinks.end());
  updateSinkMinLevel();
}

void FRLogger::setThreadContext(const std::string& context) { t_context = context; }

const char* FRLogger::levelName(LogLevel level) {
  switch (level) {
    case LogLevel::Trace: return "TRACE";
    case LogLevel::Debug: return "DEBUG";
    case LogLevel::Info: return "INFO";
    case LogLevel::Warn: return "WARN";
    case LogLevel::Error: return "ERROR";
    default: return "OFF";
  }
}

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
