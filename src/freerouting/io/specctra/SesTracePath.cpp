#include "freerouting/io/specctra/SesTracePath.hpp"

#include "freerouting/board/model/items/DrillItem.hpp"
#include "freerouting/board/model/trace/PolylineTrace.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/Point.hpp"
#include "freerouting/geometry/planar/Polyline.hpp"
#include "freerouting/geometry/planar/Shape.hpp"

#include <cmath>
#include <limits>

namespace freerouting::io::specctra {

namespace planar = geometry::planar;
using board::model::trace::PolylineTrace;

namespace {

bool isExactPoint(const std::vector<planar::PointPtr>& corners) {
  for (const planar::PointPtr& corner : corners) {
    if (!corners[0]->equals(*corner)) {
      return false;
    }
  }
  return true;
}

bool collapsesSegment(const std::vector<Rational>& coordinates, const std::vector<planar::PointPtr>& original) {
  for (std::size_t index = 1; index < original.size(); index++) {
    if (!original[index - 1]->equals(*original[index]) &&
        SesNumbers::toDouble(coordinates[2 * index - 2]) == SesNumbers::toDouble(coordinates[2 * index]) &&
        SesNumbers::toDouble(coordinates[2 * index - 1]) == SesNumbers::toDouble(coordinates[2 * index + 1])) {
      return true;
    }
  }
  return false;
}

std::vector<Rational> encode(const std::vector<planar::PointPtr>& corners, const CoordinateTransform& transform,
                             const Rational& scale) {
  std::array<double, 2> origin = transform.boardToDsn(planar::Point::ZERO()->toFloat());
  Rational baseX = SesNumbers::fromDouble(origin[0]);
  Rational baseY = SesNumbers::fromDouble(origin[1]);
  std::vector<Rational> encoded(corners.size() * 2);
  for (std::size_t index = 0; index < corners.size(); index++) {
    datastructures::BigIntAux::RationalCoordinates point = corners[index]->exactCoordinates();
    if (point.z.sign() == 0) {
      throw SesNumberError("Non-finite SES trace coordinate");
    }
    encoded[2 * index] = Rational(point.x) / Rational(point.z) / scale + baseX;
    encoded[2 * index + 1] = Rational(point.y) / Rational(point.z) / scale + baseY;
    for (int axis = 0; axis < 2; axis++) {
      double value = SesNumbers::toDouble(encoded[2 * index + axis]);
      constexpr double kLongMin = static_cast<double>(std::numeric_limits<long long>::min());
      constexpr double kLongMax = static_cast<double>(std::numeric_limits<long long>::max());
      if (!std::isfinite(value) || value <= kLongMin || value >= kLongMax) {
        throw SesNumberError("Non-finite or out-of-range SES trace coordinate");
      }
    }
  }
  return encoded;
}

}  // namespace

SesTracePath SesTracePath::from(PolylineTrace& wire, const CoordinateTransform& transform) {
  return from(wire, transform, SesNumbers::fromDouble(transform.dsnToBoard(1)));
}

SesTracePath SesTracePath::from(PolylineTrace& wire, const CoordinateTransform& transform, const Rational& scale) {
  const std::vector<planar::PointPtr>& corners = wire.polyline()->corners();
  if (corners.size() < 2) {
    throw SesNumberError("SES trace has fewer than two source corners");
  }
  bool exactPoint = isExactPoint(corners);
  std::vector<planar::PointPtr> original = corners;
  std::vector<planar::PointPtr> snapped = corners;
  for (std::size_t index = 0; index < corners.size(); index++) {
    if (!exactPoint && (index == 0 || index == corners.size() - 1)) {
      std::optional<planar::FloatPoint> endpoint = snappedEndpoint(wire, index == 0);
      if (endpoint) {
        snapped[index] = endpoint->round();
      }
    }
  }
  std::vector<Rational> encoded = encode(snapped, transform, scale);
  if (collapsesSegment(encoded, corners)) {
    encoded = encode(original, transform, scale);
    if (collapsesSegment(encoded, corners)) {
      throw SesNumberError("A nonzero SES segment cannot be represented at floating output precision");
    }
  }
  return SesTracePath(std::move(encoded));
}

void SesTracePath::write(const std::string& layer, double width, const datastructures::IdentifierType& identifier,
                         datastructures::IndentFileWriter& file) const {
  if (!std::isfinite(width) || width <= 0) {
    throw SesNumberError("SES trace width must be finite and positive");
  }
  write(layer, SesNumbers::fromDouble(width), identifier, file);
}

void SesTracePath::write(const std::string& layer, const Rational& width,
                         const datastructures::IdentifierType& identifier,
                         datastructures::IndentFileWriter& file) const {
  if (width.sign() <= 0) {
    throw SesNumberError("SES trace width must be finite and positive");
  }
  file.startScope();
  file.write("path ");
  identifier.write(layer, file.stream());
  file.write(" " + SesNumbers::format(width));
  for (std::size_t index = 0; index < coordinates_.size(); index += 2) {
    file.newLine();
    file.write(SesNumbers::format(coordinates_[index]) + " " + SesNumbers::format(coordinates_[index + 1]));
  }
  file.endScope();
}

std::optional<planar::FloatPoint> SesTracePath::snappedEndpoint(PolylineTrace& wire, bool startSide) {
  planar::PointPtr corner = startSide ? wire.firstCorner() : wire.lastCorner();
  planar::FloatPoint cornerFloat = corner->toFloat();
  board::model::items::ItemSet contacts = startSide ? wire.getStartContacts() : wire.getEndContacts();
  int layer = wire.getLayer();
  for (board::model::items::Item* contact : contacts) {
    auto* drill = dynamic_cast<board::model::items::DrillItem*>(contact);
    if (drill == nullptr) {
      continue;
    }
    if (layer < drill->firstLayer() || layer > drill->lastLayer()) {
      continue;
    }
    planar::ShapePtr padShape = drill->getShape(layer - drill->firstLayer());
    if (padShape == nullptr) {
      continue;
    }
    planar::FloatPoint center = drill->getCenter()->toFloat();
    double centerDistance = cornerFloat.distance(center);
    if (centerDistance <= 0.5) {
      return std::nullopt;
    }
    if (centerDistance <= padShape->borderDistance(center)) {
      return center;
    }
  }
  return std::nullopt;
}

}  // namespace freerouting::io::specctra
