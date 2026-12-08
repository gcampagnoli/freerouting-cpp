#include "freerouting/FastCast.hpp"
#include "freerouting/io/specctra/parser/BoardShapeToDsn.hpp"

#include "freerouting/geometry/planar/Circle.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/PolylineShape.hpp"
#include "freerouting/io/specctra/parser/Circle.hpp"
#include "freerouting/io/specctra/parser/Polygon.hpp"
#include "freerouting/io/specctra/parser/Rectangle.hpp"
#include "freerouting/logger/FRLogger.hpp"

namespace freerouting::io::specctra::parser {

namespace planar = geometry::planar;
using logger = freerouting::logger::FRLogger;

ShapePtr boardToDsn(const CoordinateTransform& transform, const planar::Shape& boardShape, const LayerPtr& layer) {
  if (const auto* box = fastCast<const planar::IntBox>(&boardShape)) {
    return std::make_shared<Rectangle>(layer, transform.boardToDsn(*box));
  }
  if (dynamic_cast<const planar::PolylineShape*>(&boardShape) != nullptr) {
    std::vector<planar::FloatPoint> corners = boardShape.cornerApproxArr();
    return std::make_shared<Polygon>(layer, transform.boardToDsn(corners));
  }
  if (const auto* boardCircle = dynamic_cast<const planar::Circle*>(&boardShape)) {
    double diameter = 2 * transform.boardToDsn(boardCircle->radius);
    std::array<double, 2> centerCoordinates = transform.boardToDsn(boardCircle->center->toFloat());
    return std::make_shared<Circle>(layer, diameter, centerCoordinates[0], centerCoordinates[1]);
  }
  logger::warn("CoordinateTransform.board_to_dsn not yet implemented for boardShape");
  return nullptr;
}

ShapePtr boardToDsnRel(const CoordinateTransform& transform, const planar::Shape& boardShape,
                       const LayerPtr& layer) {
  if (const auto* box = fastCast<const planar::IntBox>(&boardShape)) {
    return std::make_shared<Rectangle>(layer, transform.boardToDsnRel(*box));
  }
  if (dynamic_cast<const planar::PolylineShape*>(&boardShape) != nullptr) {
    std::vector<planar::FloatPoint> corners = boardShape.cornerApproxArr();
    return std::make_shared<Polygon>(layer, transform.boardToDsnRel(corners));
  }
  if (const auto* boardCircle = dynamic_cast<const planar::Circle*>(&boardShape)) {
    double diameter = 2 * transform.boardToDsn(boardCircle->radius);
    std::array<double, 2> centerCoordinates = transform.boardToDsnRel(boardCircle->center->toFloat());
    return std::make_shared<Circle>(layer, diameter, centerCoordinates[0], centerCoordinates[1]);
  }
  logger::warn("CoordinateTransform.board_to_dsn not yet implemented for boardShape");
  return nullptr;
}

}  // namespace freerouting::io::specctra::parser
