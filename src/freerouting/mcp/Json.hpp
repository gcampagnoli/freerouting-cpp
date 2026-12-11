#pragma once
// Minimal JSON value for the MCP server (JSON-RPC 2.0): parse, build, serialize. Objects keep
// their insertion order. Numbers are doubles; integral values serialize without a fraction.

#include <cstdint>
#include <initializer_list>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace freerouting::mcp {

class Json {
 public:
  enum class Type { Null, Bool, Number, String, Array, Object };
  using Member = std::pair<std::string, Json>;

  Json() = default;
  Json(std::nullptr_t) {}
  Json(bool value) : type_(Type::Bool), bool_(value) {}
  Json(int value) : type_(Type::Number), number_(value) {}
  Json(long value) : type_(Type::Number), number_(static_cast<double>(value)) {}
  Json(long long value) : type_(Type::Number), number_(static_cast<double>(value)) {}
  Json(unsigned value) : type_(Type::Number), number_(value) {}
  Json(unsigned long value) : type_(Type::Number), number_(static_cast<double>(value)) {}
  Json(unsigned long long value) : type_(Type::Number), number_(static_cast<double>(value)) {}
  Json(double value) : type_(Type::Number), number_(value) {}
  Json(const char* value) : type_(Type::String), string_(value) {}
  Json(std::string value) : type_(Type::String), string_(std::move(value)) {}

  static Json array(std::vector<Json> items = {});
  static Json object(std::initializer_list<Member> members = {});
  /// Throws std::runtime_error with the offset on malformed input.
  static Json parse(const std::string& text);

  Type type() const { return type_; }
  bool isNull() const { return type_ == Type::Null; }
  bool isBool() const { return type_ == Type::Bool; }
  bool isNumber() const { return type_ == Type::Number; }
  bool isString() const { return type_ == Type::String; }
  bool isArray() const { return type_ == Type::Array; }
  bool isObject() const { return type_ == Type::Object; }

  bool asBool() const { return bool_; }
  double asNumber() const { return number_; }
  const std::string& asString() const { return string_; }
  const std::vector<Json>& items() const { return items_; }
  const std::vector<Member>& members() const { return members_; }

  /// Object member or nullptr.
  const Json* find(const std::string& key) const;
  /// Object member; a null value when missing.
  const Json& operator[](const std::string& key) const;
  /// Sets (replaces) an object member; turns a null value into an object.
  Json& set(const std::string& key, Json value);
  /// Appends to an array; turns a null value into an array.
  Json& push(Json value);

  std::string dump() const;

 private:
  void dumpTo(std::string& out) const;

  Type type_ = Type::Null;
  bool bool_ = false;
  double number_ = 0;
  std::string string_;
  std::vector<Json> items_;
  std::vector<Member> members_;
};

std::string base64Encode(const std::string& bytes);
/// Ignores whitespace; throws std::runtime_error on other invalid characters.
std::string base64Decode(const std::string& text);

}  // namespace freerouting::mcp
