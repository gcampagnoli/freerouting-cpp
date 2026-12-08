#pragma once
// Port of app.freerouting.board.state.CoordinateTransform (the PrintableShape conversions for the
// GUI are not ported yet).

#include "freerouting/board/model/structure/Unit.hpp"
#include "freerouting/geometry/planar/FloatPoint.hpp"

#include <stdexcept>

namespace freerouting::board::state {

/// Transformation between board units and user units.
class CoordinateTransform {
 public:
  using Unit = model::structure::Unit;

  CoordinateTransform(double userUnitFactor, Unit userUnit, double boardUnitFactor, Unit boardUnit)
      : userUnit(userUnit),
        userUnitFactor(userUnitFactor),
        boardUnit(boardUnit),
        boardUnitFactor(boardUnitFactor),
        scaleFactor_(boardUnitFactor / userUnitFactor) {
    if (userUnitFactor != 1.0) throw std::runtime_error("userUnitFactor must be 1.0");
  }

  const Unit userUnit;
  const double userUnitFactor;
  const Unit boardUnit;
  const double boardUnitFactor;

  double boardToUser(double value) const {
    return model::structure::scale(value * scaleFactor_, boardUnit, userUnit);
  }
  geometry::planar::FloatPoint boardToUser(const geometry::planar::FloatPoint& point) const {
    return {boardToUser(point.x), boardToUser(point.y)};
  }
  double userToBoard(double value) const {
    return model::structure::scale(value / scaleFactor_, userUnit, boardUnit);
  }
  geometry::planar::FloatPoint userToBoard(const geometry::planar::FloatPoint& point) const {
    return {userToBoard(point.x), userToBoard(point.y)};
  }

 private:
  double scaleFactor_;
};

}  // namespace freerouting::board::state
