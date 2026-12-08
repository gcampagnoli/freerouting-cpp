#pragma once
// Port of app.freerouting.board.model.items.Pin

#include "freerouting/board/model/items/DrillItem.hpp"
#include "freerouting/board/model/items/PadPlaneConnection.hpp"
#include "freerouting/core/library/PadOval.hpp"

#include <functional>
#include <list>
#include <optional>
#include <string>

namespace freerouting::board::model::items {

/// A pin of a component on the board.
class Pin : public DrillItem {
 public:
  /// Restriction for a trace leaving the pin: allowed direction and minimal length.
  struct TraceExitRestriction {
    geometry::planar::DirectionPtr direction;
    double minLength;
  };

  Pin(int componentId, int pinIndex, std::vector<int> netNumbers, int clearanceClassIndex, int id,
      FixedState fixedState, facade::BasicBoard* board);

  /// The index of this pin in the library package of its component.
  const int pinIndex;

  std::string className() const override { return "pin"; }
  std::string toString() const override;

  geometry::planar::VectorPtr relativeLocation() const;
  geometry::planar::PointPtr getCenter() override;
  core::library::Padstack* getPadstack() const override;
  ItemPtr copy(int id) const override;
  void assignComponentId(int id) override;

  const std::optional<PadPlaneConnection>& getPlaneConnection() const { return planeConnection_; }
  void setPlaneConnection(std::optional<PadPlaneConnection> planeConnection) {
    planeConnection_ = std::move(planeConnection);
  }
  /// The name of this pin in its package; nullopt if the component is not found.
  std::optional<std::string> name() const;
  int getPinIndex() const { return pinIndex; }
  int getNetTieClusterId() const { return netTieClusterId_; }
  void setNetTieClusterId(int netTieClusterId);

  geometry::planar::ShapePtr getShape(int index) override;
  /// Transforms a padstack shape to its placement on the board; nullptr on failure.
  geometry::planar::ShapePtr transformToBoard(const geometry::planar::ShapePtr& padstackShape) const;
  /// The oval of the pad on shape index placed on the board; nullopt if none.
  std::optional<core::library::PadOval> getPlacedOval(int index) const;
  int getPadstackLayer(int index) const;

  std::vector<TraceExitRestriction> getTraceExitRestrictions(int layer);
  bool hasTraceExitRestrictions();
  bool drillAllowed() const { return firstLayer() == lastLayer(); }
  bool viaMayAttach() const { return false; }
  bool isObstacle(const Item& other) const override;
  static bool arePiecesOfOnePad(const Pin& pin1, const Pin& pin2);
  static std::string getBasePinName(const std::string& pinName);

  void turn90Degree(int factor, const geometry::planar::IntPoint& pole) override;
  void rotateApprox(double angleInDegree, const geometry::planar::FloatPoint& pole) override;
  void changePlacementSide(const geometry::planar::IntPoint& pole) override;
  void clearDerivedData() override;

  std::set<Pin*, datastructures::ComparableLess> getSwappablePins();
  bool isSelectedByFilter(const actions::ItemSelectionFilter& filter) const override;
  bool swap(Pin& other);
  Pin* getChangedTo() const { return changedTo_; }
  bool isPlacedOnFront() const override;
  double getMinWidth(int layer) const;
  int getTraceNeckdownHalfwidth(int layer) const;
  double getMaxWidth(int layer) const;

  /// Exit direction of the pin nearest to the trace; nullptr if none.
  geometry::planar::DirectionPtr calcNearestExitRestrictionDirection(
      const geometry::planar::Polyline& tracePolyline, int traceHalfWidth, int layer);
  std::optional<geometry::planar::FloatPoint> nearestTraceExitCorner(
      const geometry::planar::FloatPoint& fromPoint, int traceHalfWidth, int layer);

  ItemSet getNormalContacts() override;
  /// Pins whose copper overlaps this pin and that are accepted by accept.
  std::list<Pin*> copperOverlappingPins(const std::function<bool(const Pin&)>& accept);
  std::list<Pin*> overlappingNettedPins();

 private:
  static bool isSameLogicalPad(const Pin& pin1, const Pin& pin2);

  int netTieClusterId_ = 0;
  std::optional<PadPlaneConnection> planeConnection_;
  Pin* changedTo_ = this;
  std::optional<std::vector<geometry::planar::ShapePtr>> precalculatedShapes_;
};

}  // namespace freerouting::board::model::items
