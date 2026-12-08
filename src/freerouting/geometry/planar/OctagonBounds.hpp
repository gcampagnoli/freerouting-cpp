#pragma once
// Port only: the 8 border values of an IntOctagon as a plain value, so hot loops (the shape tree
// searches) test octagon intersection inline on data stored next to the tree node instead of
// calling the out-of-line virtual IntOctagon::intersects through a pointer.

#include <algorithm>

namespace freerouting::geometry::planar {

struct OctagonBounds {
  int leftX = 0;
  int rightX = 0;
  int bottomY = 0;
  int topY = 0;
  int lowerLeftDiagonalX = 0;
  int upperRightDiagonalX = 0;
  int upperLeftDiagonalX = 0;
  int lowerRightDiagonalX = 0;

  /// Bounds of the IntOctagon equal to the box (lx, ly, ux, uy) (Java IntBox.to_IntOctagon).
  static OctagonBounds ofBox(int lx, int ly, int ux, int uy) {
    return {lx, ux, ly, uy, lx + ly, ux + uy, lx - uy, ux - ly};
  }

  /// Java IntOctagon.intersects(IntOctagon): true if the closed octagons have a common point.
  bool intersects(const OctagonBounds& other) const {
    int isLx = std::max(other.leftX, leftX);
    int isRx = std::min(other.rightX, rightX);
    if (isLx > isRx) return false;
    int isLy = std::max(other.bottomY, bottomY);
    int isUy = std::min(other.topY, topY);
    if (isLy > isUy) return false;
    int isLlx = std::max(other.lowerLeftDiagonalX, lowerLeftDiagonalX);
    int isUrx = std::min(other.upperRightDiagonalX, upperRightDiagonalX);
    if (isLlx > isUrx) return false;
    int isUlx = std::max(other.upperLeftDiagonalX, upperLeftDiagonalX);
    int isLrx = std::min(other.lowerRightDiagonalX, lowerRightDiagonalX);
    return isUlx <= isLrx;
  }

  /// Java IntOctagon.overlaps(IntOctagon): true if the interiors intersect.
  bool overlaps(const OctagonBounds& other) const {
    int isLx = std::max(other.leftX, leftX);
    int isRx = std::min(other.rightX, rightX);
    if (isLx >= isRx) return false;
    int isLy = std::max(other.bottomY, bottomY);
    int isUy = std::min(other.topY, topY);
    if (isLy >= isUy) return false;
    int isLlx = std::max(other.lowerLeftDiagonalX, lowerLeftDiagonalX);
    int isUrx = std::min(other.upperRightDiagonalX, upperRightDiagonalX);
    if (isLlx >= isUrx) return false;
    int isUlx = std::max(other.upperLeftDiagonalX, upperLeftDiagonalX);
    int isLrx = std::min(other.lowerRightDiagonalX, lowerRightDiagonalX);
    return isUlx < isLrx;
  }
};

}  // namespace freerouting::geometry::planar
