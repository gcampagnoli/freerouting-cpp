#pragma once
// Port of app.freerouting.rules.ViaInfo, ViaInfos and ViaRule

#include "freerouting/java_string.hpp"

#include <algorithm>
#include <memory>
#include <string>
#include <vector>

namespace freerouting::core::library {
class Padstack;
}

namespace freerouting::rules {

class BoardRules;

/// Information about a combination of via padstack, clearance class and drill-to-SMD permission.
/// Shared (shared_ptr) between ViaInfos and the ViaRules that use it. printInfo is not ported yet.
class ViaInfo {
 public:
  ViaInfo(std::string name, core::library::Padstack* padstack, int clearanceClassIndex,
          bool drillToSmdAllowed, const BoardRules* boardRules)
      : boardRules_(boardRules),
        name_(std::move(name)),
        padstack_(padstack),
        clearanceClassIndex_(clearanceClassIndex),
        attachSmdAllowed_(drillToSmdAllowed) {}

  const std::string& getName() const { return name_; }
  void setName(const std::string& name) { name_ = name; }
  std::string toString() const { return name_; }

  core::library::Padstack* getPadstack() const { return padstack_; }
  void setPadstack(core::library::Padstack* padstack) { padstack_ = padstack; }

  int getClearanceClassIndex() const { return clearanceClassIndex_; }
  void setClearanceClassIndex(int index) { clearanceClassIndex_ = index; }

  bool attachSmdAllowed() const { return attachSmdAllowed_; }
  void setAttachSmdAllowed(bool value) { attachSmdAllowed_ = value; }

  int compareTo(const ViaInfo& other) const { return javaCompareTo(name_, other.name_); }

  const BoardRules* boardRules() const { return boardRules_; }

 private:
  const BoardRules* boardRules_;
  std::string name_;
  core::library::Padstack* padstack_;
  int clearanceClassIndex_;
  bool attachSmdAllowed_;
};

using ViaInfoPtr = std::shared_ptr<ViaInfo>;

/// The list of all via informations of the board.
class ViaInfos {
 public:
  /// Appends viaInfo; false if a via info with the same name exists.
  bool add(const ViaInfoPtr& viaInfo) {
    if (nameExists(viaInfo->getName())) return false;
    list_.push_back(viaInfo);
    return true;
  }
  int count() const { return static_cast<int>(list_.size()); }
  const ViaInfoPtr& get(int index) const { return list_.at(static_cast<size_t>(index)); }
  /// Via info with name; nullptr if none.
  ViaInfoPtr get(const std::string& name) const {
    for (const auto& v : list_) {
      if (v->getName() == name) return v;
    }
    return nullptr;
  }
  bool nameExists(const std::string& name) const { return get(name) != nullptr; }
  bool remove(const ViaInfo* viaInfo) {
    auto it = std::find_if(list_.begin(), list_.end(),
                           [viaInfo](const ViaInfoPtr& v) { return v.get() == viaInfo; });
    if (it == list_.end()) return false;
    list_.erase(it);
    return true;
  }
  const std::vector<ViaInfoPtr>& all() const { return list_; }

 private:
  std::vector<ViaInfoPtr> list_;
};

/// An ordered list of via infos used for routing a net class. The first via is preferred.
class ViaRule {
 public:
  explicit ViaRule(std::string name) : name(std::move(name)) {}

  static const std::shared_ptr<ViaRule>& EMPTY() {
    static const std::shared_ptr<ViaRule> kEmpty = std::make_shared<ViaRule>("empty");
    return kEmpty;
  }

  const std::string name;

  void appendVia(const ViaInfoPtr& via) { list_.push_back(via); }
  bool removeVia(const ViaInfo* via) {
    auto it = std::find_if(list_.begin(), list_.end(),
                           [via](const ViaInfoPtr& v) { return v.get() == via; });
    if (it == list_.end()) return false;
    list_.erase(it);
    return true;
  }
  int viaCount() const { return static_cast<int>(list_.size()); }
  const ViaInfoPtr& getVia(int index) const { return list_.at(static_cast<size_t>(index)); }
  std::string toString() const { return name; }

  bool contains(const ViaInfo* viaInfo) const {
    return std::any_of(list_.begin(), list_.end(),
                       [viaInfo](const ViaInfoPtr& v) { return v.get() == viaInfo; });
  }
  bool containsPadstack(const core::library::Padstack* padstack) const {
    return std::any_of(list_.begin(), list_.end(),
                       [padstack](const ViaInfoPtr& v) { return v->getPadstack() == padstack; });
  }
  /// First via info whose padstack spans exactly fromLayer..toLayer; nullptr if none.
  ViaInfoPtr getLayerRange(int fromLayer, int toLayer) const;
  /// Swaps the positions of first and second; false if one is not in the rule.
  bool swap(const ViaInfo* first, const ViaInfo* second);

 private:
  std::vector<ViaInfoPtr> list_;
};

using ViaRulePtr = std::shared_ptr<ViaRule>;

}  // namespace freerouting::rules
