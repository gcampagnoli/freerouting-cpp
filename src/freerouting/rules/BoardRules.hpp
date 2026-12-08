#pragma once
// Port of app.freerouting.rules.BoardRules

#include "freerouting/board/model/structure/AngleRestriction.hpp"
#include "freerouting/board/model/structure/LayerStructure.hpp"
#include "freerouting/rules/ClearanceMatrix.hpp"
#include "freerouting/rules/DifferentialPair.hpp"
#include "freerouting/rules/MeanderPatternType.hpp"
#include "freerouting/rules/Net.hpp"
#include "freerouting/rules/NetClass.hpp"
#include "freerouting/rules/NetMeanderConstraint.hpp"
#include "freerouting/rules/PinClearanceSource.hpp"
#include "freerouting/rules/ViaInfo.hpp"

#include <map>
#include <memory>
#include <set>
#include <string>
#include <vector>

namespace freerouting::board::model::items {
class Item;
}

namespace freerouting::rules {

/// Contains the rules and constraints required for items to be inserted into a routing board.
class BoardRules {
 public:
  BoardRules(board::model::structure::LayerStructurePtr layerStructure,
             ClearanceMatrix clearanceMatrix);
  BoardRules(const BoardRules&) = delete;
  /// Deep copy for RoutingBoard::deepCopy (Java serialization): nets, net classes, via infos and
  /// via rules are new objects; padstacks stay shared (the library is shared by board copies).
  std::unique_ptr<BoardRules> deepCopy() const;
  BoardRules& operator=(const BoardRules&) = delete;

  /// The matrix describing the spacing restrictions between item clearance classes.
  ClearanceMatrix clearanceMatrix;
  /// Describes the electrical nets on the board.
  Nets nets;
  /// The information for routing vias.
  ViaInfos viaInfos;
  /// The names of the via rules (first one is the default).
  std::vector<ViaRulePtr> viaRules;
  NetClasses netClasses;
  DifferentialPairs differentialPairs;

  /// Tolerance for clearance comparisons in micrometers.
  double clearanceToleranceUm = 1.0;
  /// Origin of the pin clearance classes (empty = Java null).
  std::map<int, PinClearanceSource> pinClearanceSources;

  // ---- meander constraints ----
  void initDefaultMeanderConstraints(double mmToBoardScale);
  bool hasExplicitMeanderConstraint(MeanderPatternType type) const {
    return explicitMeanderConstraints_.count(type) > 0;
  }
  NetMeanderConstraint getDefaultMeanderConstraint(MeanderPatternType type) const;
  void setDefaultMeanderConstraint(MeanderPatternType type, const NetMeanderConstraint& c);
  NetMeanderConstraint getMeanderConstraint(const Net* net, MeanderPatternType fallbackType) const;
  NetMeanderConstraint getMeanderConstraint(const Net* net) const;

  static int defaultClearanceClass() { return 1; }
  static int clearanceClassNone() { return 0; }

  /// Trace half width of the net on layer (at least the minimum allowed half width).
  int getTraceHalfWidth(int netNumber, int layer) const;
  bool traceWidthsAreLayerDependent(int netNumber) const;
  int getMinTraceHalfWidth() const { return minTraceHalfWidth_; }
  /// Smallest positive trace half width of all net classes on active layers.
  int getMinNetClassTraceHalfWidth() const;
  int getMinAllowedTraceHalfWidth() const { return minAllowedTraceHalfWidth_; }
  void setMinAllowedTraceHalfWidth(int value) { minAllowedTraceHalfWidth_ = std::max(0, value); }
  int getMaxTraceHalfWidth() const { return maxTraceHalfWidth_; }

  int getHoleClearance() const { return holeClearance_; }
  void setHoleClearance(int value) { holeClearance_ = std::max(0, value); }
  int getMinHoleToHole() const { return minHoleToHole_; }
  void setMinHoleToHole(int value) { minHoleToHole_ = std::max(0, value); }
  bool isExactCopper() const { return exactCopper_; }
  void setExactCopper(bool value) { exactCopper_ = value; }
  bool isViaInPad() const { return viaInPad_; }
  bool isViaTouchingPad() const { return viaTouchingPad_; }
  void setViaInPad(bool viaInPad, bool viaTouchingPad) {
    viaInPad_ = viaInPad;
    viaTouchingPad_ = viaTouchingPad;
  }

  void setDefaultTraceHalfWidth(int layer, int value);
  int getDefaultTraceHalfWidth(int layer) { return getDefaultNetClass()->getTraceHalfWidth(layer); }
  void setDefaultTraceHalfWidths(int value);

  /// The default net class (created on first use).
  NetClass* getDefaultNetClass();
  NetClass* getNewNetClass();
  NetClass* getNewNetClass(const std::string& name);
  /// Creates a via rule from the via infos with the via clearance class of netClass.
  void createDefaultViaRule(NetClass* netClass, const std::string& name);
  void createDefaultNetClass();
  NetClass* appendNetClass();
  /// Appends a net class with name, or returns the existing one.
  NetClass* appendNetClass(const std::string& name);

  /// The first via rule; nullptr if none.
  ViaRulePtr getDefaultViaRule() const { return viaRules.empty() ? nullptr : viaRules.front(); }
  ViaRulePtr getViaRule(const std::string& name) const;

  // ---- clearance class maintenance (implemented with the board items) ----
  void changeClearanceClassIndex(int fromIndex, int toIndex,
                                 const std::vector<board::model::items::Item*>& boardItems);
  bool removeClearanceClass(int index, const std::vector<board::model::items::Item*>& boardItems);

  double getPinEdgeToTurnDist() const { return pinEdgeToTurnDist_; }
  void setPinEdgeToTurnDist(double value) { pinEdgeToTurnDist_ = value; }
  bool getIgnoreConduction() const { return ignoreConduction_; }
  void setIgnoreConduction(bool value) { ignoreConduction_ = value; }
  board::model::structure::AngleRestriction getTraceAngleRestriction() const {
    return traceAngleRestriction_;
  }
  void setTraceAngleRestriction(board::model::structure::AngleRestriction r) {
    traceAngleRestriction_ = r;
  }
  bool getUseSlowAutorouteAlgorithm() const { return useSlowAutorouteAlgorithm_; }
  void setUseSlowAutorouteAlgorithm(bool value) { useSlowAutorouteAlgorithm_ = value; }

  /// Maximum diameter of the first via of the default via rule; 0 if none.
  double getDefaultViaDiameter() const;

  const board::model::structure::LayerStructurePtr& layerStructure() const {
    return layerStructure_;
  }

 private:
  board::model::structure::LayerStructurePtr layerStructure_;
  board::model::structure::AngleRestriction traceAngleRestriction_ =
      board::model::structure::AngleRestriction::FORTYFIVE_DEGREE;
  bool ignoreConduction_ = true;
  int minTraceHalfWidth_ = 100000;
  int maxTraceHalfWidth_ = 100;
  int minAllowedTraceHalfWidth_ = 0;
  double pinEdgeToTurnDist_ = 0;
  bool useSlowAutorouteAlgorithm_ = false;
  int holeClearance_ = 0;
  int minHoleToHole_ = 0;
  bool exactCopper_ = true;
  bool viaInPad_ = false;
  bool viaTouchingPad_ = false;
  std::map<MeanderPatternType, NetMeanderConstraint> defaultMeanderConstraints_;
  std::set<MeanderPatternType> explicitMeanderConstraints_;
};

}  // namespace freerouting::rules
