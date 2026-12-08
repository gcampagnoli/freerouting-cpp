#pragma once
// Port of app.freerouting.io.CoordinateTransform (numeric part; the conversions to Specctra
// shapes are added with io/specctra).

#include "freerouting/geometry/planar/FloatPoint.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/Line.hpp"
#include "freerouting/geometry/planar/Point.hpp"
#include "freerouting/geometry/planar/Vector.hpp"

#include <array>
#include <vector>

namespace freerouting::io {

/// Transformation between board coordinates and DSN file coordinates.
class CoordinateTransform {
 public:
  CoordinateTransform(double scaleFactor, double baseX, double baseY)
      : scaleFactor_(scaleFactor), baseX_(baseX), baseY_(baseY) {}

  double boardToDsn(double value) const { return value / scaleFactor_; }

  std::array<double, 2> boardToDsn(const geometry::planar::FloatPoint& point) const {
    return {boardToDsn(point.x) + baseX_, boardToDsn(point.y) + baseY_};
  }

  std::vector<double> boardToDsn(const std::vector<geometry::planar::FloatPoint>& points) const {
    std::vector<double> result(2 * points.size());
    for (size_t i = 0; i < points.size(); i++) {
      result[2 * i] = boardToDsn(points[i].x) + baseX_;
      result[2 * i + 1] = boardToDsn(points[i].y) + baseY_;
    }
    return result;
  }

  std::vector<double> boardToDsn(const std::vector<geometry::planar::LinePtr>& lines) const {
    std::vector<double> result(4 * lines.size());
    for (size_t i = 0; i < lines.size(); i++) {
      geometry::planar::FloatPoint a = lines[i]->a->toFloat();
      geometry::planar::FloatPoint b = lines[i]->b->toFloat();
      result[4 * i] = boardToDsn(a.x) + baseX_;
      result[4 * i + 1] = boardToDsn(a.y) + baseY_;
      result[4 * i + 2] = boardToDsn(b.x) + baseX_;
      result[4 * i + 3] = boardToDsn(b.y) + baseY_;
    }
    return result;
  }

  std::array<double, 2> boardToDsn(const geometry::planar::Vector& vector) const {
    geometry::planar::FloatPoint value = vector.toFloat();
    return {boardToDsn(value.x), boardToDsn(value.y)};
  }

  std::array<double, 4> boardToDsn(const geometry::planar::IntBox& box) const {
    return {box.ll->x / scaleFactor_ + baseX_, box.ll->y / scaleFactor_ + baseY_,
            box.ur->x / scaleFactor_ + baseX_, box.ur->y / scaleFactor_ + baseY_};
  }

  std::array<double, 2> boardToDsnRel(const geometry::planar::FloatPoint& point) const {
    return {boardToDsn(point.x), boardToDsn(point.y)};
  }

  std::vector<double> boardToDsnRel(const std::vector<geometry::planar::FloatPoint>& points) const {
    std::vector<double> result(2 * points.size());
    for (size_t i = 0; i < points.size(); i++) {
      result[2 * i] = boardToDsn(points[i].x);
      result[2 * i + 1] = boardToDsn(points[i].y);
    }
    return result;
  }

  std::array<double, 4> boardToDsnRel(const geometry::planar::IntBox& box) const {
    return {box.ll->x / scaleFactor_, box.ll->y / scaleFactor_, box.ur->x / scaleFactor_,
            box.ur->y / scaleFactor_};
  }

  double dsnToBoard(double value) const { return value * scaleFactor_; }

  geometry::planar::FloatPoint dsnToBoard(const double* tuple) const {
    return {dsnToBoard(tuple[0] - baseX_), dsnToBoard(tuple[1] - baseY_)};
  }

  geometry::planar::FloatPoint dsnToBoardRel(const double* tuple) const {
    return {dsnToBoard(tuple[0]), dsnToBoard(tuple[1])};
  }

 private:
  double scaleFactor_;
  double baseX_;
  double baseY_;
};

}  // namespace freerouting::io
