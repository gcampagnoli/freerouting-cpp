#pragma once
// Port of app.freerouting.rules.NetClass and NetClasses

#include "freerouting/board/model/structure/LayerStructure.hpp"
#include "freerouting/rules/DefaultItemClearanceClasses.hpp"
#include "freerouting/rules/NetLengthConstraint.hpp"
#include "freerouting/rules/NetMeanderConstraint.hpp"
#include "freerouting/rules/ViaInfo.hpp"

#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace freerouting::rules {

class ClearanceMatrix;

/// Describes routing rules for individual nets. printInfo is not ported yet.
class NetClass {
 public:
  NetClass(std::string name, board::model::structure::LayerStructurePtr layerStructure,
           const ClearanceMatrix* clearanceMatrix, bool ignoredByAutorouter);

  DefaultItemClearanceClasses defaultItemClearanceClasses;
  bool isIgnoredByAutorouter;
  bool isRoutedFirst = false;

  std::string toString() const { return name_; }
  const std::string& getName() const { return name_; }
  void setName(const std::string& name) { name_ = name; }

  /// Sets the trace half width on all layers.
  void setTraceHalfWidth(int value);
  void setTraceHalfWidth(int layer, int value);
  void setTraceHalfWidthOnInner(int value);
  int layerCount() const { return static_cast<int>(traceHalfWidthArr_.size()); }
  /// Trace half width on layer; 0 if out of range.
  int getTraceHalfWidth(int layer) const;

  /// Copies all settings except name, layer structure and clearance matrix.
  void copySettingsFrom(const NetClass& other);

  int getTraceClearanceClass() const { return traceClearanceClass_; }
  void setTraceClearanceClass(int clearanceClass) { traceClearanceClass_ = clearanceClass; }

  const ViaRulePtr& getViaRule() const { return viaRule_; }
  void setViaRule(ViaRulePtr viaRule) { viaRule_ = std::move(viaRule); }

  bool isShoveFixed() const { return shoveFixed_; }
  void setShoveFixed(bool value) { shoveFixed_ = value; }
  bool getPullTight() const { return pullTight_; }
  void setPullTight(bool value) { pullTight_ = value; }
  bool getIgnoreCyclesWithAreas() const { return ignoreCyclesWithAreas_; }
  void setIgnoreCyclesWithAreas(bool value) { ignoreCyclesWithAreas_ = value; }

  double getMinimumTraceLength() const { return minimumTraceLength_; }
  void setMinimumTraceLength(double value) { minimumTraceLength_ = value; }
  double getMaximumTraceLength() const { return maximumTraceLength_; }
  void setMaximumTraceLength(double value) { maximumTraceLength_ = value; }
  NetLengthConstraint getLengthConstraint() const {
    return {minimumTraceLength_, maximumTraceLength_};
  }
  /// std::nullopt resets the constraint (Java null).
  void setLengthConstraint(const std::optional<NetLengthConstraint>& constraint) {
    minimumTraceLength_ = constraint ? constraint->minLength : 0;
    maximumTraceLength_ = constraint ? constraint->maxLength : 0;
  }

  const NetMeanderConstraint& getMeanderConstraint() const { return meanderConstraint_; }
  /// std::nullopt resets to UNCONSTRAINED (Java null).
  void setMeanderConstraint(const std::optional<NetMeanderConstraint>& constraint) {
    meanderConstraint_ = constraint ? *constraint : NetMeanderConstraint::UNCONSTRAINED();
  }
  bool hasMeanderConstraint() const { return meanderConstraint_.isConstrained(); }

  bool isActiveRoutingLayer(int layerNumber) const;
  void setActiveRoutingLayer(int layerNumber, bool active);
  void setAllLayersActive(bool value);
  void setAllInnerLayersActive(bool value);

  /// True if the trace width differs between the signal layers.
  bool traceWidthIsLayerDependent() const;
  /// True if the trace width differs between the inner signal layers.
  bool traceWidthIsInnerLayerDependent() const;

  const ClearanceMatrix* clearanceMatrix() const { return clearanceMatrix_; }
  /// For BoardRules::deepCopy: points the copy to the copied matrix and via rule.
  void rebindForCopy(const ClearanceMatrix* clearanceMatrix, ViaRulePtr viaRule) {
    clearanceMatrix_ = clearanceMatrix;
    viaRule_ = std::move(viaRule);
  }

 private:
  const ClearanceMatrix* clearanceMatrix_;
  board::model::structure::LayerStructurePtr boardLayerStructure_;
  std::vector<int> traceHalfWidthArr_;
  std::vector<bool> activeRoutingLayerArr_;
  std::string name_;
  ViaRulePtr viaRule_;
  int traceClearanceClass_ = 0;
  bool shoveFixed_ = false;
  bool pullTight_ = true;
  bool ignoreCyclesWithAreas_ = false;
  double minimumTraceLength_ = 0;
  double maximumTraceLength_ = 0;
  NetMeanderConstraint meanderConstraint_ = NetMeanderConstraint::UNCONSTRAINED();
};

using NetClassPtr = std::shared_ptr<NetClass>;

/// Contains the array of net classes for interactive routing.
class NetClasses {
 public:
  int count() const { return static_cast<int>(classArr_.size()); }
  NetClass* get(int index) const { return classArr_.at(static_cast<size_t>(index)).get(); }
  /// Net class with name; nullptr if none.
  NetClass* get(const std::string& name) const;

  NetClass* append(const std::string& name,
                   board::model::structure::LayerStructurePtr layerStructure,
                   const ClearanceMatrix* clearanceMatrix, bool ignoredByAutorouter);
  /// Appends a net class with a generated name ("class<n>").
  NetClass* append(board::model::structure::LayerStructurePtr layerStructure,
                   const ClearanceMatrix* clearanceMatrix);

  /// Net class with the given trace half width on all layers, clearance class and via rule.
  NetClass* find(int traceHalfWidth, int traceClearanceClass, const ViaRule* viaRule) const;
  NetClass* find(const std::vector<int>& traceHalfWidthArr, int traceClearanceClass,
                 const ViaRule* viaRule) const;

  /// Removes netClass. The object is kept alive (raw pointers to it stay valid, as Java's GC).
  bool remove(const NetClass* netClass);
  /// For BoardRules::deepCopy: appends a copy of source (rebind it afterwards).
  NetClass* appendCopy(const NetClass& source) {
    classArr_.push_back(std::make_shared<NetClass>(source));
    return classArr_.back().get();
  }

 private:
  std::vector<NetClassPtr> classArr_;
  std::vector<NetClassPtr> removed_;
};

}  // namespace freerouting::rules
