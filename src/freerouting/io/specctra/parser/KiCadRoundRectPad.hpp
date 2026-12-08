#pragma once
// Port of app.freerouting.io.specctra.parser.KiCadRoundRectPad

#include "freerouting/board/model/structure/Unit.hpp"
#include "freerouting/io/specctra/parser/Shape.hpp"

#include <string>
#include <vector>

namespace freerouting::io::specctra::parser {

/// Corrects the polygon of old KiCad round-rect pads, whose exported outline is slightly larger
/// than the real pad (the corner arcs were enlarged by a legacy compensation factor).
class KiCadRoundRectPad {
 public:
  KiCadRoundRectPad() = delete;

  static ShapePtr correct(const std::string& padstackName, const ShapePtr& shape,
                          board::model::structure::Unit dsnUnit, const CoordinateTransform* coordinateTransform);

  static double legacyRealRadiusUm(double nameRadiusUm);
  static bool isOnOutlineOnceAround(const std::vector<double>& coor, double centreX, double centreY,
                                    double halfWidth, double halfHeight, double radius, double tolerance);
  static int segmentsPerQuarter(double radiusUm);
  static std::vector<double> corners(double left, double bottom, double right, double top, double radius,
                                     int n, double margin);
};

}  // namespace freerouting::io::specctra::parser
