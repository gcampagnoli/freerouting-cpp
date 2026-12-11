#pragma once
// Minimal port of app.freerouting.logger.FRLogger.
// The Java version writes through log4j and keeps a LogEntries list for the GUI;
// here messages go to stderr with the log4j2 console layout of the Java version
// ("yyyy-MM-dd HH:mm:ss.SSS LEVEL  message", local time).
// The structured trace API is kept so that routing
// code can be ported unchanged; it is a no-op unless tracing is enabled.

#include <exception>
#include <functional>
#include <string>

namespace freerouting::logger {

enum class LogLevel { Trace = 0, Debug = 1, Info = 2, Warn = 3, Error = 4, Off = 5 };

/// C++ only: a log line handed to the sinks (the Java LogEntries list of the GUI / API).
struct LogRecord {
  std::string timestamp;  // "yyyy-MM-dd HH:mm:ss.SSS", local time
  LogLevel level;
  std::string message;
  std::string context;  // FRLogger::setThreadContext of the logging thread, may be empty
};
using LogSink = std::function<void(const LogRecord&)>;

class FRLogger {
 public:
  static void setEnabled(bool value);
  static void setLevel(LogLevel level);
  static LogLevel level();

  static void info(const std::string& msg);
  static void warn(const std::string& msg);
  static void debug(const std::string& msg);
  static void error(const std::string& msg, const std::exception* exception = nullptr);
  static void trace(const std::string& msg);

  static bool isTraceEnabled();
  static bool isGranularTraceActive();

  /// Structured trace (method, operation, message, impacted items). Returns isTraceEnabled().
  static bool trace(const std::string& method, const std::string& operation,
                    const std::string& message, const std::string& impactedItems);

  static void disableLogging();

  /// C++ only. Sinks get the records at or above minLevel, whatever the console level. A sink
  /// must not log itself. Returns an id for removeSink.
  static int addSink(LogSink sink, LogLevel minLevel = LogLevel::Info);
  static void removeSink(int id);
  /// C++ only. Tag of the records of the calling thread (e.g. a job id); empty clears it.
  static void setThreadContext(const std::string& context);

  static const char* levelName(LogLevel level);

  /// Java defaultFloatFormat.format(value): DecimalFormat("0.00", Locale.US).
  static std::string formatFloat(double value);
  /// Java defaultSignedFloatFormat.format(value): DecimalFormat("+0.00;-0.00", Locale.US).
  static std::string formatSignedFloat(double value);
  /// Java formatDuration: "[h hours ][m minutes ]s.ss seconds".
  static std::string formatDuration(double totalSeconds);
  /// Java formatScore: "score (n unrouted and v violation[s])".
  static std::string formatScore(float score, int incomplete, int violations);
  /// Java traceEntry / traceExit: times an operation; traceExit returns the seconds (millisecond
  /// resolution like Java) and writes a TRACE message.
  static void traceEntry(const std::string& perfId);
  static double traceExit(const std::string& perfId);

  static bool granularTraceEnabled;
};

}  // namespace freerouting::logger
