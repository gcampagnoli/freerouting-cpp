#pragma once
// Port of app.freerouting.datastructures.PlanarDelaunayTriangulation

#include "freerouting/geometry/planar/PlanarFwd.hpp"

#include <memory>
#include <vector>

namespace freerouting::datastructures {

/// Delaunay triangulation of the corners of a set of objects (randomised incremental algorithm
/// with a history graph for point location). The insertion order is shuffled with a fixed seed
/// (java.util.Random(99)), so the result is deterministic and identical to the Java version.
class PlanarDelaunayTriangulation {
 public:
  /// Interface for objects whose corners are triangulated.
  class Storable {
   public:
    virtual ~Storable() = default;
    virtual std::vector<geometry::planar::PointPtr> getTriangulationCorners() const = 0;
  };

  /// Edge of the triangulation between corners of two objects.
  struct ResultEdge {
    geometry::planar::PointPtr startPoint;
    const Storable* startObject;
    geometry::planar::PointPtr endPoint;
    const Storable* endObject;
  };

  explicit PlanarDelaunayTriangulation(const std::vector<const Storable*>& objectList);
  ~PlanarDelaunayTriangulation();
  PlanarDelaunayTriangulation(const PlanarDelaunayTriangulation&) = delete;
  PlanarDelaunayTriangulation& operator=(const PlanarDelaunayTriangulation&) = delete;

  /// All edges of the triangulation between object corners (degenerate edges first, then the
  /// triangle edges ordered by creation).
  std::vector<ResultEdge> getEdgeLines() const;

  /// Checks the consistency of the triangulation (for debugging).
  bool validate() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace freerouting::datastructures
