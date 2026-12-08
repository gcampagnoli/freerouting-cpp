// Port of app.freerouting.geometry.planar.LineSegment
#include "freerouting/geometry/planar/LineSegment.hpp"

#include "freerouting/datastructures/Signum.hpp"
#include "freerouting/geometry/planar/Direction.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/IntDirection.hpp"
#include "freerouting/geometry/planar/IntOctagon.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/IntVector.hpp"
#include "freerouting/geometry/planar/Limits.hpp"
#include "freerouting/geometry/planar/Line.hpp"
#include "freerouting/geometry/planar/Polyline.hpp"
#include "freerouting/geometry/planar/PolylineShape.hpp"
#include "freerouting/geometry/planar/RationalPoint.hpp"
#include "freerouting/geometry/planar/Simplex.hpp"
#include "freerouting/geometry/planar/TileShape.hpp"
#include "freerouting/java_compat.hpp"
#include "freerouting/logger/FRLogger.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace freerouting::geometry::planar {

using logger::FRLogger;

namespace {

int roundToInt(double d) { return static_cast<int32_t>(javaRound(d)); }

bool withinIntegerBounds(const BigInt& coordinate) {
  return bigCompare(abs(coordinate), Limits::CRIT_INT_BIG) <= 0;
}

int signumAsInt(int v) { return v > 0 ? 1 : (v < 0 ? -1 : 0); }

}  // namespace

LineSegment::LineSegment(LinePtr startLine, LinePtr middleLine, LinePtr endLine)
    : start_(std::move(startLine)), middle_(std::move(middleLine)), end_(std::move(endLine)) {}

LineSegment::LineSegment(const Polyline& polyline, int no) {
  if (no <= 0 || no >= static_cast<int>(polyline.lines.size()) - 1) {
    FRLogger::warn("LineSegment from Polyline: no out of range");
    return;
  }
  start_ = polyline.lines[static_cast<size_t>(no - 1)];
  middle_ = polyline.lines[static_cast<size_t>(no)];
  end_ = polyline.lines[static_cast<size_t>(no + 1)];
}

LineSegment::LineSegment(const PolylineShape& shape, int no) {
  int lineCount = shape.borderLineCount();
  if (no < 0 || no >= lineCount) {
    FRLogger::warn("LineSegment from TileShape: no out of range");
    return;
  }
  start_ = (no == 0) ? shape.borderLine(lineCount - 1) : shape.borderLine(no - 1);
  middle_ = shape.borderLine(no);
  end_ = (no == lineCount - 1) ? shape.borderLine(0) : shape.borderLine(no + 1);
}

PointPtr LineSegment::startPoint() const {
  if (!precalculatedStartPoint_) precalculatedStartPoint_ = middle_->intersection(*start_);
  return precalculatedStartPoint_;
}

PointPtr LineSegment::endPoint() const {
  if (!precalculatedEndPoint_) precalculatedEndPoint_ = middle_->intersection(*end_);
  return precalculatedEndPoint_;
}

FloatPoint LineSegment::startPointApprox() const {
  if (precalculatedStartPoint_) return precalculatedStartPoint_->toFloat();
  return start_->intersectionApprox(*middle_);
}

FloatPoint LineSegment::endPointApprox() const {
  if (precalculatedEndPoint_) return precalculatedEndPoint_->toFloat();
  return end_->intersectionApprox(*middle_);
}

LineSegment LineSegment::opposite() const {
  return LineSegment(end_->opposite(), middle_->opposite(), start_->opposite());
}

PolylinePtr LineSegment::toPolyline() const {
  return Polyline::make(std::vector<LinePtr>{start_, middle_, end_});
}

SimplexPtr LineSegment::toSimplex() const {
  std::vector<LinePtr> lines(4);
  lines[0] = (this->endPoint()->sideOf(*start_) == Side::ON_THE_RIGHT) ? start_->opposite() : start_;
  lines[1] = middle_;
  lines[2] = middle_->opposite();
  lines[3] = (this->startPoint()->sideOf(*end_) == Side::ON_THE_RIGHT) ? end_->opposite() : end_;
  return Simplex::getInstance(lines);
}

LinePtr LineSegment::splitLine(const PointPtr& point) const {
  if (!contains(point.get())) return nullptr;
  if (dynamic_cast<const IntPoint*>(point.get())) {
    return Line::make(point, *middle_->direction()->turn45Degree(2));
  }
  if (start_->sideOf(*point) == Side::COLLINEAR) return start_;
  if (end_->sideOf(*point) == Side::COLLINEAR) return end_;
  const auto& rational = dynamic_cast<const RationalPoint&>(*point);
  BigInt baseX = rational.x / rational.z;  // truncating, as BigInteger.divide
  BigInt baseY = rational.y / rational.z;
  if (!withinIntegerBounds(baseX) || !withinIntegerBounds(baseY)) return nullptr;
  static constexpr int offsets[5][2] = {{0, 0}, {1, 0}, {0, 1}, {-1, 0}, {0, -1}};
  for (const auto& offset : offsets) {
    BigInt ax = baseX + offset[0];
    BigInt ay = baseY + offset[1];
    if (!withinIntegerBounds(ax) || !withinIntegerBounds(ay)) continue;
    BigInt dx = rational.x - ax * rational.z;
    BigInt dy = rational.y - ay * rational.z;
    BigInt divisor = gcd(dx, dy);
    if (divisor == 0) continue;
    dx = dx / divisor;
    dy = dy / divisor;
    for (int sign : {1, -1}) {
      BigInt bx = ax + dx * sign;
      BigInt by = ay + dy * sign;
      if (!withinIntegerBounds(bx) || !withinIntegerBounds(by)) continue;
      LinePtr cap = Line::make(bigToIntExact(ax), bigToIntExact(ay), bigToIntExact(bx),
                               bigToIntExact(by));
      if (!middle_->isParallel(*cap) && middle_->intersection(*cap)->equals(*point)) return cap;
    }
  }
  return nullptr;
}

bool LineSegment::contains(const Point* point) const {
  if (point == nullptr || point->isInfinite()) return false;
  if (middle_->sideOf(*point) != Side::COLLINEAR) return false;
  PointPtr first = startPoint();
  PointPtr last = endPoint();
  return point->compareX(*first) * point->compareX(*last) <= 0 &&
         point->compareY(*first) * point->compareY(*last) <= 0;
}

IntBoxPtr LineSegment::boundingBox() const {
  FloatPoint startCorner = middle_->intersectionApprox(*start_);
  FloatPoint endCorner = middle_->intersectionApprox(*end_);
  double llx = std::min(startCorner.x, endCorner.x);
  double lly = std::min(startCorner.y, endCorner.y);
  double urx = std::max(startCorner.x, endCorner.x);
  double ury = std::max(startCorner.y, endCorner.y);
  return IntBox::make(javaDoubleToInt(std::floor(llx)), javaDoubleToInt(std::floor(lly)),
                      javaDoubleToInt(std::ceil(urx)), javaDoubleToInt(std::ceil(ury)));
}

IntOctagonPtr LineSegment::boundingOctagon() const {
  FloatPoint startCorner = middle_->intersectionApprox(*start_);
  FloatPoint endCorner = middle_->intersectionApprox(*end_);
  double lx = std::floor(std::min(startCorner.x, endCorner.x));
  double ly = std::floor(std::min(startCorner.y, endCorner.y));
  double rx = std::ceil(std::max(startCorner.x, endCorner.x));
  double uy = std::ceil(std::max(startCorner.y, endCorner.y));
  double startXminusY = startCorner.x - startCorner.y;
  double endXminusY = endCorner.x - endCorner.y;
  double ulx = std::floor(std::min(startXminusY, endXminusY));
  double lrx = std::ceil(std::max(startXminusY, endXminusY));
  double startXplusY = startCorner.x + startCorner.y;
  double endXplusY = endCorner.x + endCorner.y;
  double llx = std::floor(std::min(startXplusY, endXplusY));
  double urx = std::ceil(std::max(startXplusY, endXplusY));
  IntOctagon result(javaDoubleToInt(lx), javaDoubleToInt(ly), javaDoubleToInt(rx),
                    javaDoubleToInt(uy), javaDoubleToInt(ulx), javaDoubleToInt(lrx),
                    javaDoubleToInt(llx), javaDoubleToInt(urx));
  return result.normalize();
}

LineSegment LineSegment::changeLengthApprox(double newLength) const {
  FloatPoint newEndPoint = startPointApprox().changeLength(endPointApprox(), newLength);
  DirectionPtr perpendicularDirection = middle_->direction()->turn45Degree(2);
  LinePtr newEndLine = Line::make(newEndPoint.round(), *perpendicularDirection);
  return LineSegment(start_, middle_, newEndLine);
}

std::vector<LinePtr> LineSegment::intersection(const LineSegment& other) const {
  if (!this->boundingBox()->intersects(*other.boundingBox())) return {};
  Side startPointSide = startPoint()->sideOf(*other.middle_);
  Side endPointSide = endPoint()->sideOf(*other.middle_);
  if (startPointSide == Side::COLLINEAR && endPointSide == Side::COLLINEAR) {
    LineSegment thisSorted = this->sortEndpointsInXY();
    LineSegment otherSorted = other.sortEndpointsInXY();
    const LineSegment* leftLine;
    const LineSegment* rightLine;
    if (thisSorted.startPoint()->compareXY(*otherSorted.startPoint()) <= 0) {
      leftLine = &thisSorted;
      rightLine = &otherSorted;
    } else {
      leftLine = &otherSorted;
      rightLine = &thisSorted;
    }
    int cmp = leftLine->endPoint()->compareXY(*rightLine->startPoint());
    if (cmp < 0) return {};
    if (cmp == 0) return {leftLine->end_};
    std::vector<LinePtr> result(2);
    result[0] = rightLine->start_;
    if (rightLine->endPoint()->compareXY(*leftLine->endPoint()) >= 0) {
      result[1] = leftLine->end_;
    } else {
      result[1] = rightLine->end_;
    }
    return result;
  }
  if (startPointSide == endPointSide ||
      other.startPoint()->sideOf(*this->middle_) == other.endPoint()->sideOf(*this->middle_)) {
    return {};
  }
  return {other.middle_};
}

std::vector<IntPointPtr> LineSegment::stairApproximation(double width, bool toTheRight) const {
  IntPointPtr startPoint = this->startPoint()->toFloat().round();
  IntPointPtr endPoint = this->endPoint()->toFloat().round();
  if (startPoint->equals(*endPoint)) return {};
  if (startPoint->x == endPoint->x || startPoint->y == endPoint->y) {
    return {startPoint, endPoint};
  }
  int dx = endPoint->x - startPoint->x;
  int dy = endPoint->y - startPoint->y;
  int absDx = javaAbs(dx);
  int absDy = javaAbs(dy);
  bool functionOfX = absDx >= absDy;
  int stairWidth;
  int stairCount;
  if (functionOfX) {
    stairWidth = std::max(1, roundToInt((width * static_cast<double>(absDx)) / absDy));
    stairCount = (absDx - 1) / stairWidth + 1;
    if (endPoint->x < startPoint->x) stairWidth = -stairWidth;
  } else {
    stairWidth = std::max(1, roundToInt((width * static_cast<double>(absDy)) / absDx));
    stairCount = (absDy - 1) / stairWidth + 1;
    if (endPoint->y < startPoint->y) stairWidth = -stairWidth;
  }
  std::vector<IntPointPtr> result(static_cast<size_t>(2 * stairCount + 1));
  result[0] = startPoint;
  double det = static_cast<double>(dx) * static_cast<double>(dy);
  bool changeXfirst = (toTheRight && det > 0) || (!toTheRight && det < 0);
  size_t currentIndex = 0;
  int prevLinePointX = startPoint->x;
  int prevLinePointY = startPoint->y;
  for (int i = 1; i < stairCount; i++) {
    int currentLinePointX;
    int currentLinePointY;
    if (functionOfX) {
      currentLinePointX = startPoint->x + i * stairWidth;
      currentLinePointY = roundToInt(this->getLine()->functionValueApprox(currentLinePointX));
    } else {
      currentLinePointY = startPoint->y + i * stairWidth;
      currentLinePointX = roundToInt(this->getLine()->functionInYValueApprox(currentLinePointY));
    }
    ++currentIndex;
    result[currentIndex] = changeXfirst ? IntPoint::make(currentLinePointX, prevLinePointY)
                                        : IntPoint::make(prevLinePointX, currentLinePointY);
    ++currentIndex;
    result[currentIndex] = IntPoint::make(currentLinePointX, currentLinePointY);
    prevLinePointX = currentLinePointX;
    prevLinePointY = currentLinePointY;
  }
  ++currentIndex;
  result[currentIndex] = changeXfirst ? IntPoint::make(endPoint->x, prevLinePointY)
                                      : IntPoint::make(prevLinePointX, endPoint->y);
  ++currentIndex;
  result[currentIndex] = endPoint;
  return result;
}

std::vector<IntPointPtr> LineSegment::stairApproximation45(double width, bool toTheRight) const {
  IntPointPtr startPoint = this->startPoint()->toFloat().round();
  IntPointPtr endPoint = this->endPoint()->toFloat().round();
  if (startPoint->equals(*endPoint)) return {};
  IntVectorPtr delta = endPoint->differenceByInt(*startPoint);
  if (delta->isMultipleOf45Degree()) return {startPoint, endPoint};
  int absDeltaX = javaAbs(delta->x);
  int absDeltaY = javaAbs(delta->y);
  bool functionOfX = absDeltaX >= absDeltaY;
  double det = static_cast<double>(delta->x) * static_cast<double>(delta->y);
  int stairWidth;
  int stairCount;
  if (functionOfX) {
    stairWidth = std::max(1, roundToInt((width * static_cast<double>(absDeltaX)) / absDeltaY));
    stairCount = (absDeltaX - 1) / stairWidth + 1;
    if (endPoint->x < startPoint->x) stairWidth = -stairWidth;
  } else {
    stairWidth = std::max(1, roundToInt((width * static_cast<double>(absDeltaY)) / absDeltaX));
    stairCount = (absDeltaX - 1) / stairWidth + 1;  // Java uses absDelta.x here as well
    if (endPoint->y < startPoint->y) stairWidth = -stairWidth;
  }
  std::vector<IntPointPtr> result(static_cast<size_t>(2 * stairCount + 1));
  result[0] = startPoint;
  IntPointPtr prevLinePoint = startPoint;
  size_t currentIndex = 0;
  for (int i = 1; i <= stairCount; i++) {
    IntPointPtr currentLinePoint;
    int currentX;
    int currentY;
    if (i == stairCount) {
      currentLinePoint = endPoint;
    } else {
      if (functionOfX) {
        currentX = startPoint->x + i * stairWidth;
        currentY = roundToInt(this->getLine()->functionValueApprox(currentX));
      } else {
        currentY = startPoint->y + i * stairWidth;
        currentX = roundToInt(this->getLine()->functionInYValueApprox(currentY));
      }
      currentLinePoint = IntPoint::make(currentX, currentY);
    }
    int sw = signumAsInt(stairWidth);
    if (functionOfX) {
      bool diagonalFirst = (toTheRight && det < 0) || (!toTheRight && det > 0);
      if (diagonalFirst) {
        currentX = prevLinePoint->x + sw * javaAbs(currentLinePoint->y - prevLinePoint->y);
        currentY = currentLinePoint->y;
      } else {
        currentX = currentLinePoint->x - sw * javaAbs(currentLinePoint->y - prevLinePoint->y);
        currentY = prevLinePoint->y;
      }
    } else {
      bool diagonalFirst = (toTheRight && det > 0) || (!toTheRight && det < 0);
      if (diagonalFirst) {
        currentX = currentLinePoint->x;
        currentY = prevLinePoint->y + sw * javaAbs(currentLinePoint->x - prevLinePoint->x);
      } else {
        currentX = prevLinePoint->x;
        currentY = currentLinePoint->y - sw * javaAbs(currentLinePoint->x - prevLinePoint->x);
      }
    }
    ++currentIndex;
    result.at(currentIndex) = IntPoint::make(currentX, currentY);
    ++currentIndex;
    result.at(currentIndex) = currentLinePoint;
    prevLinePoint = currentLinePoint;
  }
  return result;
}

std::vector<int> LineSegment::borderIntersections(const TileShape& shape) const {
  if (!this->boundingBox()->intersects(*shape.boundingBox())) return {};
  int edgeCount = shape.borderLineCount();
  LinePtr prevLine = shape.borderLine(edgeCount - 1);
  LinePtr currentLine = shape.borderLine(0);
  int result[2] = {0, 0};
  PointPtr intersection[2];
  int intersectionCount = 0;
  PointPtr lineStart = this->startPoint();
  PointPtr lineEnd = this->endPoint();
  for (int edgeLineNo = 0; edgeLineNo < edgeCount; edgeLineNo++) {
    LinePtr nextLine =
        (edgeLineNo == edgeCount - 1) ? shape.borderLine(0) : shape.borderLine(edgeLineNo + 1);
    Side startPointSide = currentLine->sideOf(*lineStart);
    Side endPointSide = currentLine->sideOf(*lineEnd);
    if (startPointSide == Side::ON_THE_LEFT && endPointSide == Side::ON_THE_LEFT) return {};
    if (startPointSide == Side::COLLINEAR && endPointSide != Side::ON_THE_RIGHT) return {};
    if (endPointSide == Side::COLLINEAR && startPointSide != Side::ON_THE_RIGHT) return {};
    if (startPointSide != Side::ON_THE_RIGHT || endPointSide != Side::ON_THE_RIGHT) {
      PointPtr is = this->middle_->intersection(*currentLine);
      Side prevLineSideOfIs = prevLine->sideOf(*is);
      Side nextLineSideOfIs = nextLine->sideOf(*is);
      if (prevLineSideOfIs != Side::ON_THE_LEFT && nextLineSideOfIs != Side::ON_THE_LEFT) {
        if (prevLineSideOfIs == Side::COLLINEAR) {
          PointPtr prevPrevCorner =
              (edgeLineNo == 0) ? shape.corner(edgeCount - 1) : shape.corner(edgeLineNo - 1);
          PointPtr nextCorner =
              (edgeLineNo == edgeCount - 1) ? shape.corner(0) : shape.corner(edgeLineNo + 1);
          Side prevPrevCornerSide = this->middle_->sideOf(*prevPrevCorner);
          Side nextCornerSide = this->middle_->sideOf(*nextCorner);
          if (prevPrevCornerSide == Side::COLLINEAR || nextCornerSide == Side::COLLINEAR ||
              prevPrevCornerSide == nextCornerSide) {
            return {};
          }
        }
        if (nextLineSideOfIs == Side::COLLINEAR) {
          PointPtr prevCorner = shape.corner(edgeLineNo);
          PointPtr nextNextCorner;
          if (edgeLineNo == edgeCount - 2) {
            nextNextCorner = shape.corner(0);
          } else if (edgeLineNo == edgeCount - 1) {
            nextNextCorner = shape.corner(1);
          } else {
            nextNextCorner = shape.corner(edgeLineNo + 2);
          }
          Side prevCornerSide = this->middle_->sideOf(*prevCorner);
          Side nextNextCornerSide = this->middle_->sideOf(*nextNextCorner);
          if (prevCornerSide == Side::COLLINEAR || nextNextCornerSide == Side::COLLINEAR ||
              prevCornerSide == nextNextCornerSide) {
            return {};
          }
        }
        bool intersectionAlreadyHandled = false;
        for (int i = 0; i < intersectionCount; i++) {
          if (is->equals(*intersection[i])) {
            intersectionAlreadyHandled = true;
            break;
          }
        }
        if (!intersectionAlreadyHandled) {
          if (intersectionCount < 2) {
            result[intersectionCount] = edgeLineNo;
            intersection[intersectionCount] = is;
            ++intersectionCount;
          } else {
            FRLogger::warn("border_intersections: intersection_count (" +
                           std::to_string(intersectionCount) + ") is too big!");
          }
        }
      }
    }
    prevLine = currentLine;
    currentLine = nextLine;
  }
  if (intersectionCount == 0) return {};
  if (intersectionCount == 2) {
    FloatPoint is0 = intersection[0]->toFloat();
    FloatPoint is1 = intersection[1]->toFloat();
    FloatPoint currentStart = lineStart->toFloat();
    if (currentStart.distanceSquare(is1) < currentStart.distanceSquare(is0)) {
      std::swap(result[0], result[1]);
    }
    return {result[0], result[1]};
  }
  if (intersectionCount != 1) {
    FRLogger::warn("LineSegment.border_intersections: intersectionCount 1 expected");
  }
  return {result[0]};
}

LineSegment LineSegment::sortEndpointsInXY() const {
  bool swapEndlines = startPoint()->compareXY(*endPoint()) > 0;
  if (!swapEndlines) return *this;
  LineSegment result(this->end_, this->middle_, this->start_);
  result.precalculatedStartPoint_ = this->precalculatedEndPoint_;
  result.precalculatedEndPoint_ = this->precalculatedStartPoint_;
  return result;
}

}  // namespace freerouting::geometry::planar
