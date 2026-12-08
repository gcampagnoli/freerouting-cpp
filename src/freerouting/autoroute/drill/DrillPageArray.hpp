#pragma once
// Port of app.freerouting.autoroute.drill.DrillPageArray

#include "freerouting/autoroute/AutorouteDiagnostic.hpp"
#include "freerouting/autoroute/drill/DrillPage.hpp"

#include <vector>

namespace freerouting::autoroute::drill {

/// Describes the 2-dimensional array of pages of ExpansionDrills.
class DrillPageArray {
 public:
  DrillPageArray(board::facade::RoutingBoard& board, int maxPageWidth);

  /// Invalidates all drill pages intersecting with shape, so they must be recalculated.
  void invalidate(const geometry::planar::TileShape& shape);
  /// The drill pages intersecting with shape (Java LinkedList order: rows, then columns).
  std::vector<DrillPagePtr> overlappingPages(const geometry::planar::TileShape& shape) const;
  void reset();
  void emitDiagnostics(const AutorouteDiagnostic::Sink& sink, double intensity) const;
  /// All pages (row major), for ExpansionArena.
  const std::vector<std::vector<DrillPagePtr>>& pages() const { return pages_; }

 private:
  geometry::planar::IntBoxPtr bounds_;
  int columnCount_;
  int rowCount_;
  int pageWidth_;
  int pageHeight_;
  std::vector<std::vector<DrillPagePtr>> pages_;
};

}  // namespace freerouting::autoroute::drill
