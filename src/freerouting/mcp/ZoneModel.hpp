#pragma once
// Zone extracts for the CadMust-Neo placement engine (cadmust-model/1 JSON).
//
// extract: the components of one zone of the zoned router, in KiCad coordinates (nanometres, y down;
// the DSN y is negated, the back side orientation is the DSN rotation + 180), inside an outline that
// grows until the components fill at most `fill` of it, so the placer has room to move them. Every
// remote end of a backbone (a connection leaving the zone) becomes a locked one-pad footprint
// "FR_EDGE_<n>" on that outline, where the ray from the zone centre to the remote end leaves it.
//
// check: an optimized model back against the design: the new placements, the area they really take
// (cropped to the footprints), how far it grows past the area the same footprints took before and
// past the board, and the components outside the zone it would collide with.

#include "freerouting/mcp/Json.hpp"

#include <string>

namespace freerouting::board::facade {
class RoutingBoard;
}
namespace freerouting::autoroute::zoned {
struct ZoneDetail;
}

namespace freerouting::mcp {

inline constexpr const char* kZoneEdgePrefix = "FR_EDGE_";

/// The cadmust-model/1 document of a zone; summary receives the counts and the outlines in mm.
Json buildZoneModel(board::facade::RoutingBoard& board, const autoroute::zoned::ZoneDetail& zone, int zoneId,
                    double fill, double routingHalo, Json& summary);

/// The placements of an optimized zone model and what they need from the board.
Json checkZonePlacement(board::facade::RoutingBoard& board, const Json& model);

/// The DSN text with the placements of a zone model: the (place ...) entry of every model footprint
/// (FR_EDGE_ footprints skipped) gets the model's position, side and rotation, converted back to
/// the placement unit of the DSN. report receives "applied" (count) and "unknownReferences".
std::string applyZonePlacement(const std::string& dsn, const Json& model, Json& report);

/// The model outline (KiCad nm) as a rectangle in DSN board units: x0, y0, x1, y1.
struct ZoneRect {
  double x0 = 0, y0 = 0, x1 = 0, y1 = 0;
};
ZoneRect zoneModelRect(board::facade::RoutingBoard& board, const Json& model);

}  // namespace freerouting::mcp
