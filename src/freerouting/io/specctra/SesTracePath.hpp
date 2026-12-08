#pragma once
// Port of app.freerouting.io.specctra.SesTracePath

#include "freerouting/datastructures/IdentifierType.hpp"
#include "freerouting/datastructures/IndentFileWriter.hpp"
#include "freerouting/geometry/planar/FloatPoint.hpp"
#include "freerouting/io/CoordinateTransform.hpp"
#include "freerouting/io/specctra/SesNumbers.hpp"

#include <optional>
#include <string>
#include <vector>

namespace freerouting::board::model::trace {
class PolylineTrace;
}

namespace freerouting::io::specctra {

/// The exact SES coordinates of a wire path.
class SesTracePath {
 public:
  static SesTracePath from(board::model::trace::PolylineTrace& wire, const CoordinateTransform& transform);
  static SesTracePath from(board::model::trace::PolylineTrace& wire, const CoordinateTransform& transform,
                           const Rational& scale);

  void write(const std::string& layer, double width, const datastructures::IdentifierType& identifier,
             datastructures::IndentFileWriter& file) const;
  void write(const std::string& layer, const Rational& width, const datastructures::IdentifierType& identifier,
             datastructures::IndentFileWriter& file) const;

  /// The pad center if the wire end lies inside a pad of a contact drill item; nullopt otherwise.
  static std::optional<geometry::planar::FloatPoint> snappedEndpoint(board::model::trace::PolylineTrace& wire,
                                                                    bool startSide);

  const std::vector<Rational>& coordinates() const { return coordinates_; }

 private:
  explicit SesTracePath(std::vector<Rational> coordinates) : coordinates_(std::move(coordinates)) {}

  std::vector<Rational> coordinates_;
};

}  // namespace freerouting::io::specctra
