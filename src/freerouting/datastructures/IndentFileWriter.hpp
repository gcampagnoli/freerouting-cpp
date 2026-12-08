#pragma once
// Port of app.freerouting.datastructures.IndentFileWriter

#include "freerouting/logger/FRLogger.hpp"

#include <ostream>
#include <string>
#include <string_view>

namespace freerouting::datastructures {

/// Writes S-expression style files with indented scopes. Wraps a UTF-8 byte stream (Java
/// extends OutputStreamWriter; here the target is a std::ostream).
class IndentFileWriter {
 public:
  explicit IndentFileWriter(std::ostream& stream) : out_(stream) {}

  /// Java OutputStreamWriter.write(String).
  void write(std::string_view s) {
    out_ << s;
    if (!out_) logger::FRLogger::error("IndentFileWriter.write: unable to write to file");
  }

  /// Begins a new scope ("("), optionally on a new line.
  void startScope(bool newLine = true) {
    if (newLine) this->newLine();
    write(BEGIN_SCOPE);
    ++currentIndentLevel_;
  }

  /// Closes the latest open scope (")") on a new line.
  void endScope() {
    --currentIndentLevel_;
    newLine();
    write(END_SCOPE);
  }

  /// Starts a new line indented according to the current scope depth.
  void newLine() {
    write("\n");
    for (int i = 0; i < currentIndentLevel_; i++) write(INDENT_STRING);
  }

  void flush() { out_.flush(); }

  std::ostream& stream() { return out_; }

 private:
  static constexpr std::string_view INDENT_STRING = "  ";
  static constexpr std::string_view BEGIN_SCOPE = "(";
  static constexpr std::string_view END_SCOPE = ")";

  std::ostream& out_;
  int currentIndentLevel_ = 0;
};

}  // namespace freerouting::datastructures
