#pragma once
// Port of app.freerouting.board.model.structure.Component and Components

#include "freerouting/datastructures/UndoableObjects.hpp"
#include "freerouting/geometry/planar/FloatPoint.hpp"
#include "freerouting/geometry/planar/PlacementTransform.hpp"
#include "freerouting/geometry/planar/PlanarFwd.hpp"

#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace freerouting::core::library {
class Package;
class LogicalPart;
}  // namespace freerouting::core::library
namespace freerouting::board::state {
class BoardObservers;
}

namespace freerouting::board::model::structure {

class Components;

/// A placed instance of a library package on the board.
class Component : public datastructures::UndoableObjects::Storable {
 public:
  Component(std::string name, std::optional<geometry::planar::FloatPoint> exactLocation,
            double rotationInDegree, bool onFront, const core::library::Package* packageFront,
            const core::library::Package* packageBack, int id, bool positionFixed,
            std::optional<std::string> partNumber);

  const std::string name;
  /// Component number (1-based index in Components).
  const int id;
  const bool positionFixed;

  /// The location, rounded to integer; nullptr if not placed.
  geometry::planar::PointPtr getLocation() const;
  std::optional<geometry::planar::FloatPoint> getExactLocation() const;
  geometry::planar::PlacementTransform placementTransform(bool rotateFirst) const;
  void restorePose(const Component& original);
  double getRotationInDegree() const { return rotationInDegree_; }
  bool isPlaced() const { return exactLocation_.has_value() || location_ != nullptr; }
  bool placedOnFront() const { return onFront_; }
  void translateBy(const geometry::planar::Vector& vector);
  void turn90Degree(int factor, const geometry::planar::IntPoint& pole,
                    bool flipStyleRotateFirst = false);
  void rotate(double angleInDegree, const geometry::planar::IntPoint& pole,
              bool flipStyleRotateFirst);
  void changeSide(const geometry::planar::IntPoint& pole, bool flipStyleRotateFirst = false);
  int compareTo(const datastructures::ComparableObject& other) const override;
  const std::optional<std::string>& getPartNumber() const { return partNumber_; }
  std::shared_ptr<datastructures::UndoableObjects::Storable> clone() const override;
  std::string toString() const { return name; }
  const core::library::LogicalPart* getLogicalPart() const { return logicalPart_; }
  void setLogicalPart(const core::library::LogicalPart* logicalPart) { logicalPart_ = logicalPart; }
  const core::library::Package* getPackage() const;

 private:
  const core::library::Package* libPackageFront_;
  const core::library::Package* libPackageBack_;
  const std::optional<std::string> partNumber_;
  geometry::planar::PointPtr location_;
  std::optional<geometry::planar::FloatPoint> exactLocation_;
  double rotationInDegree_;
  const core::library::LogicalPart* logicalPart_ = nullptr;
  bool onFront_;
};

/// Contains the lists of components on the board.
class Components {
 public:
  Components() = default;
  Components(const Components&) = delete;
  Components& operator=(const Components&) = delete;

  Component* addPrecise(const std::string& name,
                        std::optional<geometry::planar::FloatPoint> exactLocation,
                        double rotationInDegree, bool onFront,
                        const core::library::Package* packageFront,
                        const core::library::Package* packageBack, bool positionFixed,
                        std::optional<std::string> partNumber);
  Component* add(const std::string& name, const geometry::planar::PointPtr& location,
                 double rotationInDegree, bool onFront, const core::library::Package* packageFront,
                 const core::library::Package* packageBack, bool positionFixed,
                 std::optional<std::string> partNumber);
  Component* add(const geometry::planar::PointPtr& location, double rotation, bool onFront,
                 const core::library::Package* componentPackage);
  Component* copy(const Component& original, const geometry::planar::Vector& translation,
                  const core::library::Package* componentPackage);
  /// nullptr if not found.
  Component* get(const std::string& name) const;
  /// Component with the given id (1-based); throws std::out_of_range like Java elementAt.
  Component* get(int componentId) const;
  int count() const { return static_cast<int>(componentArr_.size()); }
  std::vector<Component*> getAll() const;
  void generateSnapshot() { undoList_.generateSnapshot(); }
  bool popSnapshot() { return undoList_.popSnapshot(); }
  bool undo(state::BoardObservers* observers);
  bool redo(state::BoardObservers* observers);
  void move(int componentId, const geometry::planar::Vector& vector);
  void turn90Degree(int componentId, int factor, const geometry::planar::IntPoint& pole);
  void rotate(int componentId, double rotationInDegree, const geometry::planar::IntPoint& pole);
  void changeSide(int componentId, const geometry::planar::IntPoint& pole);
  /// For RoutingBoard::deepCopy: this (empty) list gets copies of the components of source.
  void copyFrom(const Components& source);
  bool getFlipStyleRotateFirst() const { return flipStyleRotateFirst_; }
  void setFlipStyleRotateFirst(bool value) { flipStyleRotateFirst_ = value; }

 private:
  void restoreComponentArrFromUndoList(state::BoardObservers* observers);

  datastructures::UndoableObjects undoList_;
  std::vector<std::shared_ptr<Component>> componentArr_;
  bool flipStyleRotateFirst_ = false;
};

}  // namespace freerouting::board::model::structure
