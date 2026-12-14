#pragma once
// Port of app.freerouting.settings.SettingsMerger, app.freerouting.settings.sources.SettingsSource
// and of the sources used by the command line: DefaultSettings (priority 0), DsnFileSettings (20)
// and CliSettings (60).
//
// ReflectionUtil.setFieldValue (used by the CLI "--router.<path>=<value>" arguments) is replaced by
// a table of the settings fields with their JSON (@SerializedName) and Java field names. Array
// paths through "layers" are not supported (a warning is logged).

#include "freerouting/settings/RouterSettings.hpp"

#include <istream>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <typeindex>
#include <vector>

namespace freerouting::settings {

/// One settable router setting: its path below "router." (CLI --router.<path>=<value>), its type,
/// and its value in a settings object (nullopt: not set there).
struct SettingEntry {
  std::string path;
  std::string type;
  std::optional<std::string> value;
};

/// Every leaf setting of the CLI table, in table order, with its value in settings.
std::vector<SettingEntry> listSettings(const RouterSettings& settings);

class SettingsSource {
 public:
  virtual ~SettingsSource() = default;
  /// nullopt is Java null (no settings).
  virtual std::optional<RouterSettings> getSettings() const = 0;
  virtual std::string getSourceName() const = 0;
  virtual int getPriority() const = 0;
};

class SettingsMerger {
 public:
  SettingsMerger() = default;
  explicit SettingsMerger(std::vector<std::shared_ptr<SettingsSource>> sources);
  /// Replaces a source of the same class or adds it.
  void addOrReplaceSources(const std::vector<std::shared_ptr<SettingsSource>>& newSources);
  void addOrReplaceSource(std::shared_ptr<SettingsSource> source) { addOrReplaceSources({std::move(source)}); }
  RouterSettings merge() const;
  SettingsMerger clone() const { return SettingsMerger(sources_); }

 private:
  std::vector<std::shared_ptr<SettingsSource>> sources_;
};

namespace sources {

class DefaultSettingsSource : public SettingsSource {
 public:
  std::optional<RouterSettings> getSettings() const override;
  std::string getSourceName() const override { return "Default Settings"; }
  int getPriority() const override { return 0; }
};

class DsnFileSettings : public SettingsSource {
 public:
  DsnFileSettings(std::istream& input, std::string filename);
  std::optional<RouterSettings> getSettings() const override { return settings_; }
  std::string getSourceName() const override { return "DSN file: " + filename_; }
  int getPriority() const override { return 20; }

 private:
  RouterSettings settings_;
  std::string filename_;
};

class CliSettings : public SettingsSource {
 public:
  explicit CliSettings(const std::vector<std::string>& args);
  std::optional<RouterSettings> getSettings() const override { return settings_; }
  std::string getSourceName() const override { return "CLI Arguments"; }
  int getPriority() const override { return 60; }
  std::map<std::string, std::string> getParsedArguments() const { return parsedArguments_; }

  /// ReflectionUtil.setFieldValue(settings, path, value); throws std::invalid_argument on errors.
  static void setFieldValue(RouterSettings& settings, const std::string& propertyPath, const std::string& value);

  /// Applies one router.<path> setting like the command line does (deprecated flat keys such as
  /// router.enabled, version aliases); throws std::invalid_argument on errors. Returns the value applied.
  static std::string applyRouterSettingOrThrow(RouterSettings& settings, const std::string& propertyName,
                                               std::string value);

 private:
  RouterSettings parseArguments(const std::vector<std::string>& args);
  void applyRouterSetting(RouterSettings& settings, const std::string& propertyName, std::string value);

  RouterSettings settings_;
  std::map<std::string, std::string> parsedArguments_;
};

}  // namespace sources
}  // namespace freerouting::settings
