#pragma once
// Port of app.freerouting.geometry.planar.Ellipse

#include "freerouting/geometry/planar/FloatPoint.hpp"

#include <numbers>

namespace freerouting::geometry::planar {

/// Ellipse with rotation normalised to [0, pi) and biggerRadius >= smallerRadius.
struct Ellipse {
  FloatPoint center;
  double rotation;
  double biggerRadius;
  double smallerRadius;

  Ellipse(FloatPoint center, double rotation, double radius1, double radius2) : center(center) {
    double currentRotation;
    if (radius1 >= radius2) {
      biggerRadius = radius1;
      smallerRadius = radius2;
      currentRotation = rotation;
    } else {
      biggerRadius = radius2;
      smallerRadius = radius1;
      currentRotation = rotation + 0.5 * std::numbers::pi;
    }
    while (currentRotation >= std::numbers::pi) currentRotation -= std::numbers::pi;
    while (currentRotation < 0) currentRotation += std::numbers::pi;
    this->rotation = currentRotation;
  }
};

}  // namespace freerouting::geometry::planar
