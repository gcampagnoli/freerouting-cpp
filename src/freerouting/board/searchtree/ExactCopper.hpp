#pragma once
// Port of app.freerouting.board.searchtree.ExactCopper

#include "freerouting/core/library/PadOval.hpp"
#include "freerouting/geometry/planar/FloatPoint.hpp"
#include "freerouting/geometry/planar/PlanarFwd.hpp"

#include <memory>
#include <vector>

namespace freerouting::board::searchtree {

/// Exact copper geometry (circle, segment with radius or polygon with radius) used to measure
/// clearances more precisely than the tree shapes allow.
class ExactCopper {
 public:
  /// nullptr if shape is neither a circle nor a bounded tile shape (Java null).
  static std::shared_ptr<const ExactCopper> of(const geometry::planar::Shape* shape,
                                               double grow = 0);
  static std::shared_ptr<const ExactCopper> ofOval(const core::library::PadOval& oval, double grow);

  /// Distance between the copper of a and b (0 if they overlap).
  static double distance(const ExactCopper& a, const ExactCopper& b);

  /// Distance from point to the polygon (or segment/point) given by corners.
  static double pointDistance(const std::vector<geometry::planar::FloatPoint>& corners,
                              const geometry::planar::FloatPoint& point);

  const double radius;

  ExactCopper(geometry::planar::TileShapePtr polygon, geometry::planar::FloatPoint centre,
              double radius);
  ExactCopper(std::vector<geometry::planar::FloatPoint> segment, double radius);

 private:
  static double segmentDistance(const ExactCopper& a, const ExactCopper& b);
  static double polygonDistance(const ExactCopper& a, const ExactCopper& b);

  /// Empty when Java has null corners (circle).
  bool hasCorners_;
  std::vector<geometry::planar::FloatPoint> corners_;
  geometry::planar::TileShapePtr polygon_;
  geometry::planar::FloatPoint centre_;
};

using ExactCopperPtr = std::shared_ptr<const ExactCopper>;

}  // namespace freerouting::board::searchtree
