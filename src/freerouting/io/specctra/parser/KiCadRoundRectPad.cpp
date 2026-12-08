#include "freerouting/io/specctra/parser/KiCadRoundRectPad.hpp"

#include "freerouting/io/CoordinateTransform.hpp"
#include "freerouting/io/specctra/parser/Polygon.hpp"
#include "freerouting/java_compat.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <regex>
#include <stdexcept>

namespace freerouting::io::specctra::parser {

using board::model::structure::Unit;
using board::model::structure::scale;

namespace {

const std::regex& namePattern() {
  static const std::regex pattern(
      R"(RoundRect\[[^\]]*\](?:\[[^\]]*\])?Pad_(\d+(?:\.\d*)?)x(\d+(?:\.\d*)?)_(\d+(?:\.\d*)?)_um_(\d+(?:\.\d*)?)_([0-9A-Fa-f]+))");
  return pattern;
}

const double LEGACY_COMPENSATION = 1.0 - std::cos(std::numbers::pi / 36.0);
constexpr double MAX_CORNER_EXCESS_UM = 0.5;

/// Java Long.parseLong(hex, 16) == 0; throws std::invalid_argument on overflow as Java does.
bool hexIsZero(const std::string& hex) {
  std::size_t first = hex.find_first_not_of('0');
  if (first == std::string::npos) {
    return true;
  }
  std::size_t digits = hex.size() - first;
  if (digits > 16 || (digits == 16 && std::stoi(hex.substr(first, 1), nullptr, 16) > 7)) {
    throw std::invalid_argument("For input string: \"" + hex + "\" under radix 16");
  }
  return false;
}

double outwards(double dsn, int sign, const CoordinateTransform& coordinateTransform) {
  double board = coordinateTransform.dsnToBoard(dsn);
  double nearest = std::rint(board);
  if (std::fabs(board - nearest) > 1e-6) {
    nearest = sign > 0 ? std::ceil(board) : std::floor(board);
  }
  return coordinateTransform.boardToDsn(nearest);
}

}  // namespace

ShapePtr KiCadRoundRectPad::correct(const std::string& padstackName, const ShapePtr& shape, Unit dsnUnit,
                                    const CoordinateTransform* coordinateTransform) {
  const auto* polygon = dynamic_cast<const Polygon*>(shape.get());
  if (polygon == nullptr || coordinateTransform == nullptr || polygon->coor.size() < 6) {
    return shape;
  }
  std::smatch matcher;
  if (!std::regex_match(padstackName, matcher, namePattern()) || !hexIsZero(matcher[5].str())) {
    return shape;
  }
  double widthUm = std::stod(matcher[1].str());
  double heightUm = std::stod(matcher[2].str());
  double radiusUm = legacyRealRadiusUm(std::stod(matcher[3].str()));
  double extraUm = std::stod(matcher[3].str()) - radiusUm;
  if (radiusUm <= 0 || extraUm <= 0 || 2 * radiusUm > std::min(widthUm, heightUm)) {
    return shape;
  }
  double minX = std::numeric_limits<double>::infinity();
  double minY = std::numeric_limits<double>::infinity();
  double maxX = -std::numeric_limits<double>::infinity();
  double maxY = -std::numeric_limits<double>::infinity();
  const std::vector<double>& coor = polygon->coor;
  for (std::size_t i = 0; i + 1 < coor.size(); i += 2) {
    minX = std::min(minX, coor[i]);
    maxX = std::max(maxX, coor[i]);
    minY = std::min(minY, coor[i + 1]);
    maxY = std::max(maxY, coor[i + 1]);
  }
  double excessX = (scale(maxX - minX, dsnUnit, Unit::UM) - widthUm) / 2;
  double excessY = (scale(maxY - minY, dsnUnit, Unit::UM) - heightUm) / 2;
  if (std::fabs(excessX - extraUm) > extraUm / 2 || std::fabs(excessY - extraUm) > extraUm / 2) {
    return shape;
  }
  double centreX = (minX + maxX) / 2;
  double centreY = (minY + maxY) / 2;
  if (!isOnOutlineOnceAround(coor, centreX, centreY, (maxX - minX) / 2, (maxY - minY) / 2,
                             scale(radiusUm + extraUm, Unit::UM, dsnUnit), scale(extraUm / 2, Unit::UM, dsnUnit))) {
    return shape;
  }
  double halfWidth = scale(widthUm / 2, Unit::UM, dsnUnit);
  double halfHeight = scale(heightUm / 2, Unit::UM, dsnUnit);
  double radius = scale(radiusUm, Unit::UM, dsnUnit);
  const CoordinateTransform& ct = *coordinateTransform;
  return std::make_shared<Polygon>(
      polygon->layer, corners(outwards(centreX - halfWidth, -1, ct), outwards(centreY - halfHeight, -1, ct),
                              outwards(centreX + halfWidth, 1, ct), outwards(centreY + halfHeight, 1, ct), radius,
                              segmentsPerQuarter(radiusUm), ct.boardToDsn(1)));
}

double KiCadRoundRectPad::legacyRealRadiusUm(double nameRadiusUm) {
  long long nameNm = javaRound(nameRadiusUm * 1000);
  long long guess = javaRound(nameNm / (1 + LEGACY_COMPENSATION));
  for (long long r = guess - 2; r <= guess + 2; r++) {
    if (r > 0 && r + javaRound(r * LEGACY_COMPENSATION) == nameNm) {
      return r / 1000.0;
    }
  }
  return nameRadiusUm / (1 + LEGACY_COMPENSATION);
}

bool KiCadRoundRectPad::isOnOutlineOnceAround(const std::vector<double>& coor, double centreX, double centreY,
                                              double halfWidth, double halfHeight, double radius,
                                              double tolerance) {
  std::size_t count = coor.size() / 2;
  std::vector<double> x(count);
  std::vector<double> y(count);
  std::size_t distinct = 0;
  for (std::size_t i = 0; i < count; i++) {
    double px = coor[2 * i];
    double py = coor[2 * i + 1];
    double qx = std::fabs(px - centreX) - (halfWidth - radius);
    double qy = std::fabs(py - centreY) - (halfHeight - radius);
    double distance =
        std::hypot(std::max(qx, 0.0), std::max(qy, 0.0)) + std::min(std::max(qx, qy), 0.0) - radius;
    if (std::fabs(distance) > tolerance) {
      return false;
    }
    if (distinct == 0 || std::hypot(px - x[distinct - 1], py - y[distinct - 1]) > tolerance) {
      x[distinct] = px;
      y[distinct] = py;
      distinct++;
    }
  }
  if (distinct > 1 && std::hypot(x[0] - x[distinct - 1], y[0] - y[distinct - 1]) <= tolerance) {
    distinct--;
  }
  if (distinct < 3) {
    return false;
  }
  double turning = 0;
  for (std::size_t i = 0; i < distinct; i++) {
    std::size_t j = (i + 1) % distinct;
    std::size_t k = (i + 2) % distinct;
    double ax = x[j] - x[i];
    double ay = y[j] - y[i];
    double bx = x[k] - x[j];
    double by = y[k] - y[j];
    turning += std::atan2(ax * by - ay * bx, ax * bx + ay * by);
  }
  return std::fabs(std::fabs(turning) - 2 * std::numbers::pi) < 1e-6;
}

int KiCadRoundRectPad::segmentsPerQuarter(double radiusUm) {
  int n = 1;
  while (radiusUm * (1 / std::cos(std::numbers::pi / (4 * n)) - 1) > MAX_CORNER_EXCESS_UM) {
    n++;
  }
  return n;
}

std::vector<double> KiCadRoundRectPad::corners(double left, double bottom, double right, double top,
                                               double radius, int n, double margin) {
  double step = std::numbers::pi / 2 / n;
  double along = radius * std::tan(step / 2) + margin;
  const double edgeX[] = {right, left, left, right};
  const double edgeY[] = {top, top, bottom, bottom};
  const double signX[] = {1, -1, -1, 1};
  const double signY[] = {1, 1, -1, -1};
  std::vector<double> coor(static_cast<std::size_t>(8 * n));
  std::size_t index = 0;
  for (int quarter = 0; quarter < 4; quarter++) {
    double arcCentreX = edgeX[quarter] - signX[quarter] * radius;
    double arcCentreY = edgeY[quarter] - signY[quarter] * radius;
    for (int k = 0; k < n; k++) {
      double x;
      double y;
      if (n == 1) {
        x = edgeX[quarter];
        y = edgeY[quarter];
      } else if (k == 0 || k == n - 1) {
        if ((k == 0) == (quarter % 2 == 0)) {
          x = edgeX[quarter];
          y = arcCentreY + signY[quarter] * along;
        } else {
          x = arcCentreX + signX[quarter] * along;
          y = edgeY[quarter];
        }
      } else {
        double angle = quarter * std::numbers::pi / 2 + (k + 0.5) * step;
        double distance = radius / std::cos(step / 2) + margin;
        x = arcCentreX + distance * std::cos(angle);
        y = arcCentreY + distance * std::sin(angle);
      }
      coor[index++] = x;
      coor[index++] = y;
    }
  }
  return coor;
}

}  // namespace freerouting::io::specctra::parser
