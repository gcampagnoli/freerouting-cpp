// Port of app.freerouting.geometry.planar.Simplex
#include "freerouting/geometry/planar/Simplex.hpp"

#include "freerouting/geometry/planar/Circle.hpp"
#include "freerouting/geometry/planar/Direction.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/IntDirection.hpp"
#include "freerouting/geometry/planar/IntOctagon.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/IntVector.hpp"
#include "freerouting/geometry/planar/Limits.hpp"
#include "freerouting/geometry/planar/Line.hpp"
#include "freerouting/geometry/planar/ShapeBoundingDirections.hpp"
#include "freerouting/geometry/planar/Vector.hpp"
#include "freerouting/java_compat.hpp"
#include "freerouting/logger/FRLogger.hpp"

#include <algorithm>
#include <climits>
#include <cmath>
#include <optional>
#include <stdexcept>

namespace freerouting::geometry::planar {

using logger::FRLogger;

namespace {

// Lines of a Simplex always have integer support points, so their directions are IntDirections.
const IntDirection& intDir(const Line& line) {
  return static_cast<const IntDirection&>(*line.direction());
}

const IntDirection& asIntDir(const DirectionPtr& dir) {
  return static_cast<const IntDirection&>(*dir);
}

// Java Arrays.sort(Line[]) is a stable merge sort using Line.compareTo.
void sortLines(std::vector<LinePtr>& lines) {
  std::stable_sort(lines.begin(), lines.end(),
                   [](const LinePtr& a, const LinePtr& b) { return a->compareTo(*b) < 0; });
}

}  // namespace

const SimplexPtr& Simplex::EMPTY() {
  static const SimplexPtr empty = Simplex::make({});
  return empty;
}

Simplex::Simplex(std::vector<LinePtr> lines) : lines_(std::move(lines)) {}

SimplexPtr Simplex::selfSimplex() const {
  // Java returns `this`; a stack instance has no shared owner, so hand out a copy.
  if (weak_from_this().expired()) return Simplex::make(lines_);
  return as<Simplex>(selfArea());
}

SimplexPtr Simplex::getInstance(const std::vector<LinePtr>& lines) {
  if (lines.empty()) return EMPTY();
  std::vector<LinePtr> currentArr = lines;
  sortLines(currentArr);
  Simplex currentSimplex(std::move(currentArr));
  return currentSimplex.removeRedundantLines();
}

TileShapePtr Simplex::simplifyImpl() const {
  if (this->isEmpty()) return EMPTY();
  if (this->isIntBox()) return this->boundingBox();
  if (this->isIntOctagon()) return this->toIntOctagon();
  return selfTile();
}

int Simplex::getId() const {
  int result = 0;
  for (const auto& current : lines_) {
    result = 31 * result + current->getId();
  }
  return result;
}

int Simplex::clampIndex(int index, const char* lowMsg, const char* highMsg) const {
  if (index < 0) {
    FRLogger::warn(lowMsg);
    return 0;
  }
  if (index >= static_cast<int>(lines_.size())) {
    FRLogger::warn(highMsg);
    return static_cast<int>(lines_.size()) - 1;
  }
  return index;
}

bool Simplex::cornerIsBounded(int cornerIndex) const {
  int no = clampIndex(cornerIndex, "corner: no is < 0",
                      "corner: index must be less than lines.length - 1");
  if (lines_.size() == 1) return false;
  int prevNo = (no == 0) ? static_cast<int>(lines_.size()) - 1 : no - 1;
  const IntDirection& prevDir = intDir(*lines_.at(static_cast<size_t>(prevNo)));
  const IntDirection& currentDirection = intDir(*lines_.at(static_cast<size_t>(no)));
  return prevDir.determinant(currentDirection) > 0;
}

bool Simplex::isBounded() const {
  if (lines_.empty()) return true;
  if (lines_.size() < 3) return false;
  for (int i = 0; i < static_cast<int>(lines_.size()); i++) {
    if (!cornerIsBounded(i)) return false;
  }
  return true;
}

PointPtr Simplex::corner(int cornerIndex) const {
  int no = clampIndex(cornerIndex, "Simplex.corner: no is < 0",
                      "Simplex.corner: no must be less than lines.length - 1");
  datastructures::callOnce(cornersOnce_, [this] {
    size_t n = lines_.size();
    precalculatedCorners_.resize(n);
    for (size_t i = 0; i < n; i++) {
      const Line& prev = *lines_[i == 0 ? n - 1 : i - 1];
      precalculatedCorners_[i] = lines_[i]->intersection(prev);
    }
  });
  return precalculatedCorners_.at(static_cast<size_t>(no));
}

FloatPoint Simplex::cornerApprox(int cornerIndex) const {
  if (lines_.empty()) {
    // Java returns null here.
    throw std::out_of_range("Simplex.cornerApprox: simplex is empty");
  }
  int no = clampIndex(cornerIndex, "Simplex.corner_approx: no is < 0",
                      "Simplex.corner_approx: no must be less than lines.length - 1");
  return cornerApproxArr().at(static_cast<size_t>(no));
}

std::vector<FloatPoint> Simplex::cornerApproxArr() const {
  datastructures::callOnce(floatCornersOnce_, [this] {
    size_t n = lines_.size();
    precalculatedFloatCorners_.reserve(n);
    for (size_t i = 0; i < n; i++) {
      const Line& prev = *lines_[i == 0 ? n - 1 : i - 1];
      precalculatedFloatCorners_.push_back(lines_[i]->intersectionApprox(prev));
    }
  });
  return precalculatedFloatCorners_;
}

LinePtr Simplex::borderLine(int edgeIndex) const {
  if (lines_.empty()) {
    FRLogger::warn("Simplex.borderLine : simplex is empty");
    return nullptr;
  }
  int no = clampIndex(edgeIndex, "Simplex.borderLine : no is < 0",
                      "Simplex.borderLine: no must be less than lines.length - 1");
  return lines_[static_cast<size_t>(no)];
}

int Simplex::dimension() const {
  size_t n = lines_.size();
  if (n == 0) return -1;
  if (n > 4) return 2;
  if (n == 1) return 2;
  if (n == 2) {
    if (lines_[0]->overlaps(*lines_[1])) return 1;
    return 2;
  }
  if (n == 3) {
    if (lines_[0]->overlaps(*lines_[1]) || lines_[0]->overlaps(*lines_[2]) ||
        lines_[1]->overlaps(*lines_[2])) {
      return 1;
    }
    PointPtr intersection = lines_[1]->intersection(*lines_[2]);
    Side sideOfLine0 = lines_[0]->sideOf(*intersection);
    if (sideOfLine0 == Side::ON_THE_RIGHT) return 2;
    if (sideOfLine0 == Side::ON_THE_LEFT) {
      FRLogger::debug("empty Simplex not normalized");
      return -1;
    }
    return 0;
  }
  bool collinear02 = lines_[0]->overlaps(*lines_[2]);
  bool collinear13 = lines_[1]->overlaps(*lines_[3]);
  if (collinear02 && collinear13) return 0;
  if (collinear02 || collinear13) return 1;
  return 2;
}

double Simplex::maxWidth() const {
  if (!this->isBounded()) return INT_MAX;
  double maxDistance = INT_MIN;
  double maxDistance2 = INT_MIN;
  FloatPoint gravityPoint = this->centreOfGravity();
  for (int i = 0; i < borderLineCount(); i++) {
    double currentDistance = std::fabs(lines_[static_cast<size_t>(i)]->signedDistance(gravityPoint));
    if (currentDistance > maxDistance) {
      maxDistance2 = maxDistance;
      maxDistance = currentDistance;
    } else if (currentDistance > maxDistance2) {
      maxDistance2 = currentDistance;
    }
  }
  return maxDistance + maxDistance2;
}

double Simplex::minWidth() const {
  if (!this->isBounded()) return INT_MAX;
  double minDistance = INT_MAX;
  double minDistance2 = INT_MAX;
  FloatPoint gravityPoint = this->centreOfGravity();
  for (int i = 0; i < borderLineCount(); i++) {
    double currentDistance = std::fabs(lines_[static_cast<size_t>(i)]->signedDistance(gravityPoint));
    if (currentDistance < minDistance) {
      minDistance2 = minDistance;
      minDistance = currentDistance;
    } else if (currentDistance < minDistance2) {
      minDistance2 = currentDistance;
    }
  }
  return minDistance + minDistance2;
}

// In the C++ port Line support points are always IntPoints, so the Java instanceof checks hold.
bool Simplex::isIntBox() const {
  for (int i = 0; i < static_cast<int>(lines_.size()); i++) {
    if (!lines_[static_cast<size_t>(i)]->isOrthogonal()) return false;
    if (!cornerIsBounded(i)) return false;
  }
  return true;
}

bool Simplex::isIntOctagon() const {
  for (int i = 0; i < static_cast<int>(lines_.size()); i++) {
    if (!lines_[static_cast<size_t>(i)]->isMultipleOf45Degree()) return false;
    if (!cornerIsBounded(i)) return false;
  }
  return true;
}

IntOctagonPtr Simplex::toIntOctagon() const {
  if (!isIntOctagon()) return nullptr;
  if (isEmpty()) return IntOctagon::EMPTY();
  int rx = Limits::CRIT_INT;
  int uy = Limits::CRIT_INT;
  int lrx = Limits::CRIT_INT;
  int urx = Limits::CRIT_INT;
  int lx = -Limits::CRIT_INT;
  int ly = -Limits::CRIT_INT;
  int llx = -Limits::CRIT_INT;
  int ulx = -Limits::CRIT_INT;
  for (const auto& currentLine : lines_) {
    const IntPoint& a = *currentLine->a;
    const IntPoint& b = *currentLine->b;
    if (a.y == b.y) {
      if (b.x >= a.x) ly = a.y;
      if (b.x <= a.x) uy = a.y;
    }
    if (a.x == b.x) {
      if (b.y >= a.y) rx = a.x;
      if (b.y <= a.y) lx = a.x;
    }
    if (a.y < b.y) {
      if (a.x < b.x) {
        lrx = a.x - a.y;
      } else if (a.x > b.x) {
        urx = a.x + a.y;
      }
    } else if (a.y > b.y) {
      if (a.x < b.x) {
        llx = a.x + a.y;
      } else if (a.x > b.x) {
        ulx = a.x - a.y;
      }
    }
  }
  IntOctagon result(lx, ly, rx, uy, ulx, lrx, llx, urx);
  return result.normalize();
}

SimplexPtr Simplex::translateBy(const Vector& vector) const {
  if (vector.equals(*Vector::ZERO())) return selfSimplex();
  std::vector<LinePtr> newArray;
  newArray.reserve(lines_.size());
  for (const auto& l : lines_) newArray.push_back(l->translateBy(vector));
  return Simplex::make(std::move(newArray));
}

IntBoxPtr Simplex::boundingBox() const {
  if (lines_.empty()) return IntBox::EMPTY();
  datastructures::callOnce(boxOnce_, [this] {
    double llx = INT_MAX;
    double lly = INT_MAX;
    double urx = INT_MIN;
    double ury = INT_MIN;
    for (const FloatPoint& current : cornerApproxArr()) {
      llx = std::min(llx, current.x);
      lly = std::min(lly, current.y);
      urx = std::max(urx, current.x);
      ury = std::max(ury, current.y);
    }
    precalculatedBoundingBox_ =
        IntBox::make(javaDoubleToInt(std::floor(llx)), javaDoubleToInt(std::floor(lly)),
                     javaDoubleToInt(std::ceil(urx)), javaDoubleToInt(std::ceil(ury)));
  });
  return precalculatedBoundingBox_;
}

IntOctagonPtr Simplex::boundingOctagon() const {
  datastructures::callOnce(octOnce_, [this] {
    double lx = INT_MAX;
    double ly = INT_MAX;
    double rx = INT_MIN;
    double uy = INT_MIN;
    double ulx = INT_MAX;
    double lrx = INT_MIN;
    double llx = INT_MAX;
    double urx = INT_MIN;
    for (const FloatPoint& current : cornerApproxArr()) {
      lx = std::min(lx, current.x);
      ly = std::min(ly, current.y);
      rx = std::max(rx, current.x);
      uy = std::max(uy, current.y);
      double tmp = current.x - current.y;
      ulx = std::min(ulx, tmp);
      lrx = std::max(lrx, tmp);
      tmp = current.x + current.y;
      llx = std::min(llx, tmp);
      urx = std::max(urx, tmp);
    }
    if (std::min(lx, ly) < -Limits::CRIT_INT || std::max(rx, uy) > Limits::CRIT_INT ||
        std::min(ulx, llx) < -Limits::CRIT_INT || std::max(lrx, urx) > Limits::CRIT_INT) {
      precalculatedBoundingOctagon_ = nullptr;  // Java returns null (not cached)
      return;
    }
    precalculatedBoundingOctagon_ = IntOctagon::make(
        javaDoubleToInt(std::floor(lx)), javaDoubleToInt(std::floor(ly)),
        javaDoubleToInt(std::ceil(rx)), javaDoubleToInt(std::ceil(uy)),
        javaDoubleToInt(std::floor(ulx)), javaDoubleToInt(std::ceil(lrx)),
        javaDoubleToInt(std::floor(llx)), javaDoubleToInt(std::ceil(urx)));
  });
  return precalculatedBoundingOctagon_;
}

RegularTileShapePtr Simplex::boundingShapeImpl(const ShapeBoundingDirections& dirs) const {
  return dirs.bounds(*this);
}

SimplexPtr Simplex::offset(double width) const {
  if (width == 0) return selfSimplex();
  std::vector<LinePtr> newArray;
  newArray.reserve(lines_.size());
  for (const auto& l : lines_) newArray.push_back(l->translate(-width));
  SimplexPtr offsetSimplex = Simplex::make(std::move(newArray));
  if (width < 0) offsetSimplex = offsetSimplex->removeRedundantLines();
  return offsetSimplex;
}

SimplexPtr Simplex::enlarge(double offset) const {
  if (offset == 0) return selfSimplex();
  SimplexPtr offsetSimplex = this->offset(offset);
  IntOctagonPtr boundingOct = this->boundingOctagon();
  if (!boundingOct) return EMPTY();
  IntOctagonPtr offsetOct = boundingOct->offset(offset);
  return offsetSimplex->intersection(*offsetOct->toSimplex());
}

int Simplex::indexOfRightMostCorner(const Point& fromPoint) const {
  const Point& pole = fromPoint;
  PointPtr rightMostCorner = corner(0);
  int result = 0;
  for (int i = 1; i < static_cast<int>(lines_.size()); i++) {
    PointPtr currentCorner = corner(i);
    if (currentCorner->sideOf(pole, *rightMostCorner) == Side::ON_THE_RIGHT) {
      rightMostCorner = currentCorner;
      result = i;
    }
  }
  return result;
}

SimplexPtr Simplex::intersection(const IntBox& box) const {
  return intersection(*box.toSimplex());
}

SimplexPtr Simplex::intersection(const IntOctagon& other) const {
  return intersection(*other.toSimplex());
}

SimplexPtr Simplex::intersection(const Simplex& other) const {
  if (this->isEmpty() || other.isEmpty()) return EMPTY();
  std::vector<LinePtr> newArray;
  newArray.reserve(lines_.size() + other.lines_.size());
  newArray.insert(newArray.end(), lines_.begin(), lines_.end());
  newArray.insert(newArray.end(), other.lines_.begin(), other.lines_.end());
  sortLines(newArray);
  Simplex result(std::move(newArray));
  return result.removeRedundantLines();
}

TileShapePtr Simplex::intersectionImpl(const TileShape& other) const {
  return other.intersection(*this);
}

bool Simplex::intersects(const Shape& other) const { return other.intersects(*this); }

bool Simplex::intersects(const Simplex& other) const {
  SimplexPtr is = intersection(other);
  return !is->isEmpty();
}

bool Simplex::intersects(const IntBox& box) const { return intersects(*box.toSimplex()); }

bool Simplex::intersects(const IntOctagon& octagon) const {
  return intersects(*octagon.toSimplex());
}

bool Simplex::intersects(const Circle& circle) const { return circle.intersects(*this); }

int Simplex::borderLineIndex(const Line& line) const {
  for (int i = 0; i < static_cast<int>(lines_.size()); i++) {
    if (line.equals(*lines_[static_cast<size_t>(i)])) return i;
  }
  return -1;
}

SimplexPtr Simplex::removeBorderLine(int no) const {
  if (no < 0 || no >= static_cast<int>(lines_.size())) return selfSimplex();
  std::vector<LinePtr> newArray = lines_;
  newArray.erase(newArray.begin() + no);
  return Simplex::make(std::move(newArray));
}

std::vector<TileShapePtr> Simplex::cutout(const TileShape& shape) const {
  return shape.cutoutFrom(*this);
}

std::vector<TileShapePtr> Simplex::cutoutFrom(const Simplex& outerSimplex) const {
  if (this->dimension() < 2) {
    FRLogger::warn("Simplex.cutout_from only implemented for 2-dim simplex");
    return {};
  }
  SimplexPtr innerSimplex = this->intersection(outerSimplex);
  if (innerSimplex->dimension() < 2) {
    return {outerSimplex.selfSimplex()};
  }
  int innerCornerCount = static_cast<int>(innerSimplex->lines_.size());
  std::vector<std::vector<LinePtr>> divisionLineArr(static_cast<size_t>(innerCornerCount));
  for (int innerCornerNo = 0; innerCornerNo < innerCornerCount; innerCornerNo++) {
    divisionLineArr[static_cast<size_t>(innerCornerNo)] =
        innerSimplex->calcDivisionLines(innerCornerNo, outerSimplex);
    if (divisionLineArr[static_cast<size_t>(innerCornerNo)].empty()) {
      FRLogger::warn("Simplex.cutout_from: division line is null");
      return {outerSimplex.selfSimplex()};
    }
  }
  bool checkCrossFirstLine = false;
  // Java never assigns prevDivisionLine after its initialisation; kept as is.
  LinePtr prevDivisionLine = nullptr;
  LinePtr firstDivisionLine = divisionLineArr[0][0];
  const IntDirection& firstDirection = intDir(*firstDivisionLine);
  std::vector<TileShapePtr> resultList;
  for (int innerCornerNo = 0; innerCornerNo < innerCornerCount; innerCornerNo++) {
    int nextCornerNo = (innerCornerNo + 1) % innerCornerCount;
    LinePtr nextDivisionLine = divisionLineArr[static_cast<size_t>(nextCornerNo)][0];
    const std::vector<LinePtr>& currentDivisionLines =
        divisionLineArr[static_cast<size_t>(innerCornerNo)];
    if (currentDivisionLines.size() == 2) {
      const IntDirection& currentDirection = intDir(*currentDivisionLines[0]);
      bool mergePrevDivisionLine = false;
      bool mergeFirstDivisionLine = false;
      if (prevDivisionLine) {
        const IntDirection& prevDir = intDir(*prevDivisionLine);
        if (currentDirection.determinant(prevDir) > 0) mergePrevDivisionLine = true;
      }
      if (!checkCrossFirstLine) {
        checkCrossFirstLine =
            innerCornerNo > 0 && currentDirection.determinant(firstDirection) > 0;
      }
      if (checkCrossFirstLine) {
        const IntDirection& currentDir2 = intDir(*currentDivisionLines[1]);
        if (currentDir2.determinant(firstDirection) < 0) mergeFirstDivisionLine = true;
      }
      std::vector<LinePtr> pieceLines;
      pieceLines.push_back(Line::make(currentDivisionLines[1]->b, currentDivisionLines[1]->a));
      pieceLines.push_back(currentDivisionLines[0]);
      if (mergePrevDivisionLine) pieceLines.push_back(prevDivisionLine);
      if (mergeFirstDivisionLine) {
        pieceLines.push_back(Line::make(firstDivisionLine->b, firstDivisionLine->a));
      }
      Simplex currentPiece(std::move(pieceLines));
      resultList.push_back(currentPiece.intersection(outerSimplex));
    }
    bool mergeNextDivisionLine = !nextDivisionLine->b->equals(*nextDivisionLine->a);
    LinePtr lastCurrDivisionLine = currentDivisionLines.back();
    const IntDirection& lastCurrDir = intDir(*lastCurrDivisionLine);
    bool mergeLastCurrDivisionLine = !lastCurrDivisionLine->b->equals(*lastCurrDivisionLine->a);
    bool mergePrevDivisionLine = false;
    bool mergeFirstDivisionLine = false;
    if (prevDivisionLine) {
      const IntDirection& prevDir = intDir(*prevDivisionLine);
      if (lastCurrDir.determinant(prevDir) > 0) mergePrevDivisionLine = true;
    }
    if (!checkCrossFirstLine) {
      checkCrossFirstLine =
          innerCornerNo > 0 && lastCurrDir.determinant(firstDirection) > 0 &&
          lastCurrDir.getVector()->scalarProduct(*firstDirection.getVector()) < 0;
    }
    if (checkCrossFirstLine) {
      const IntDirection& nextDir = intDir(*nextDivisionLine);
      if (nextDir.determinant(firstDirection) < 0) mergeFirstDivisionLine = true;
    }
    std::vector<LinePtr> pieceLines;
    const LinePtr& currentLine = innerSimplex->lines_[static_cast<size_t>(innerCornerNo)];
    pieceLines.push_back(Line::make(currentLine->b, currentLine->a));
    if (mergeNextDivisionLine) {
      pieceLines.push_back(Line::make(nextDivisionLine->b, nextDivisionLine->a));
    }
    if (mergeLastCurrDivisionLine) pieceLines.push_back(lastCurrDivisionLine);
    if (mergePrevDivisionLine) pieceLines.push_back(prevDivisionLine);
    if (mergeFirstDivisionLine) {
      pieceLines.push_back(Line::make(firstDivisionLine->b, firstDivisionLine->a));
    }
    Simplex currentPiece(std::move(pieceLines));
    resultList.push_back(currentPiece.intersection(outerSimplex));
  }
  return resultList;
}

std::vector<TileShapePtr> Simplex::cutoutFrom(const IntOctagon& oct) const {
  return cutoutFrom(*oct.toSimplex());
}

std::vector<TileShapePtr> Simplex::cutoutFrom(const IntBox& box) const {
  return cutoutFrom(*box.toSimplex());
}

SimplexPtr Simplex::removeRedundantLines() const {
  // Java would throw on an empty simplex here; return it unchanged instead.
  if (lines_.empty()) return selfSimplex();
  std::vector<LinePtr> lines(this->lines_.size());
  int newLength = 1;
  lines[0] = this->lines_[0];
  // The lines are owned by this->lines_ for the whole call, so raw pointers avoid the atomic
  // reference counting of the LinePtr copies.
  const Line* prev = this->lines_[0].get();
  for (size_t i = 1; i < this->lines_.size(); i++) {
    if (!this->lines_[i]->fastEquals(*prev)) {
      lines[static_cast<size_t>(newLength)] = this->lines_[i];
      prev = this->lines_[i].get();
      ++newLength;
    }
  }
  std::vector<std::optional<Side>> intersectionSides(static_cast<size_t>(newLength));
  bool tryAgain = newLength > 2;
  int indexOfLastRemovedLine = newLength;
  while (tryAgain) {
    tryAgain = false;
    int prevInd = newLength - 1;
    int nextInd;
    const Line* prevLine = lines[static_cast<size_t>(prevInd)].get();
    const Line* currentLine = lines[0].get();
    const Line* nextLine;
    for (int ind = 0; ind < newLength; ind++) {
      nextInd = (ind == newLength - 1) ? 0 : ind + 1;
      nextLine = lines[static_cast<size_t>(nextInd)].get();
      bool removeLine = false;
      const IntDirection& prevDir = intDir(*prevLine);
      const IntDirection& nextDir = intDir(*nextLine);
      double det = prevDir.determinant(nextDir);
      auto& side = intersectionSides[static_cast<size_t>(ind)];
      if (det != 0) {
        if (!side) side = currentLine->sideOfIntersection(*prevLine, *nextLine);
        if (det > 0) {
          removeLine = *side != Side::ON_THE_LEFT;
        } else if (*side == Side::ON_THE_LEFT) {
          const IntDirection& currentDirection = intDir(*currentLine);
          if (prevDir.determinant(currentDirection) > 0) {
            newLength = 0;
            tryAgain = false;
            break;
          }
        }
      } else if (prevLine->sideOf(*nextLine->a) == Side::ON_THE_LEFT) {
        newLength = 0;
        tryAgain = false;
        break;
      }
      if (removeLine) {
        tryAgain = true;
        --newLength;
        for (int i = ind; i < newLength; i++) {
          lines[static_cast<size_t>(i)] = std::move(lines[static_cast<size_t>(i + 1)]);
          intersectionSides[static_cast<size_t>(i)] = intersectionSides[static_cast<size_t>(i + 1)];
        }
        if (newLength < 3) {
          tryAgain = false;
          break;
        }
        if (ind == 0) prevInd = newLength - 1;
        intersectionSides[static_cast<size_t>(prevInd)].reset();
        nextInd = (ind >= newLength) ? 0 : ind;
        intersectionSides[static_cast<size_t>(nextInd)].reset();
        --ind;
        indexOfLastRemovedLine = ind;
      } else {
        prevLine = currentLine;
        prevInd = ind;
      }
      currentLine = nextLine;
      if (!tryAgain && ind >= indexOfLastRemovedLine) break;
    }
  }
  if (newLength == 2) {
    if (lines[0]->isParallel(*lines[1])) {
      if (lines[0]->direction()->equals(*lines[1]->direction())) {
        if (lines[1]->sideOf(*lines[0]->a) == Side::ON_THE_LEFT) lines[0] = lines[1];
        --newLength;
      } else if (lines[1]->sideOf(*lines[0]->a) == Side::ON_THE_LEFT) {
        newLength = 0;
      }
    }
  }
  if (newLength == static_cast<int>(lines.size())) return selfSimplex();
  if (newLength == 0) return EMPTY();
  lines.resize(static_cast<size_t>(newLength));
  return Simplex::make(std::move(lines));
}

std::vector<LinePtr> Simplex::calcDivisionLines(int innerCornerNo,
                                                const Simplex& outerSimplex) const {
  const LinePtr& currentInnerLine = this->lines_[static_cast<size_t>(innerCornerNo)];
  const LinePtr& prevInnerLine =
      (innerCornerNo != 0) ? this->lines_[static_cast<size_t>(innerCornerNo - 1)]
                           : this->lines_.back();
  FloatPoint intersection = currentInnerLine->intersectionApprox(*prevInnerLine);
  if (intersection.x >= INT_MAX) {
    FRLogger::warn("Simplex.calc_division_lines: intersection expected");
    return {};
  }
  IntPointPtr innerCorner = intersection.round();
  constexpr double ctolerance = 0.0001;
  bool isExact = std::fabs(innerCorner->x - intersection.x) < ctolerance &&
                 std::fabs(innerCorner->y - intersection.y) < ctolerance;
  if (!isExact) return {prevInnerLine};

  DirectionPtr firstProjectionDir = Direction::NULL_DIR();
  DirectionPtr secondProjectionDir = Direction::NULL_DIR();
  DirectionPtr prevInnerDirPtr = prevInnerLine->direction()->opposite();
  const IntDirection& prevInnerDir = asIntDir(prevInnerDirPtr);
  const IntDirection& nextInnerDir = intDir(*currentInnerLine);
  const auto& outerLines = outerSimplex.lines_;
  const int outerCount = static_cast<int>(outerLines.size());
  int outerLineNo = 0;
  double minDistance = INT_MAX;
  for (int ind = 0; ind < outerCount; ind++) {
    const Line& outerLine = *outerLines[static_cast<size_t>(outerLineNo)];
    DirectionPtr currentProjectionDir = innerCorner->perpendicularDirection(outerLine);
    if (currentProjectionDir == Direction::NULL_DIR()) {
      return {Line::make(innerCorner, innerCorner)};
    }
    bool projectionVisible = prevInnerDir.determinant(asIntDir(currentProjectionDir)) >= 0;
    if (projectionVisible) {
      double currentDistance = std::fabs(outerLine.signedDistance(innerCorner->toFloat()));
      bool secondDivisionNecessary =
          asIntDir(currentProjectionDir).determinant(nextInnerDir) < 0;
      DirectionPtr currentSecondProjectionDir = currentProjectionDir;
      if (secondDivisionNecessary) {
        bool secondProjectionVisible = false;
        int tmpOuterLineNo = outerLineNo;
        while (!secondProjectionVisible) {
          tmpOuterLineNo = (tmpOuterLineNo == outerCount - 1) ? 0 : tmpOuterLineNo + 1;
          currentSecondProjectionDir =
              innerCorner->perpendicularDirection(*outerLines[static_cast<size_t>(tmpOuterLineNo)]);
          if (currentSecondProjectionDir == Direction::NULL_DIR()) {
            return {Line::make(innerCorner, innerCorner)};
          }
          if (asIntDir(currentProjectionDir).determinant(asIntDir(currentSecondProjectionDir)) <
              0) {
            currentDistance = INT_MAX;
            break;
          }
          secondProjectionVisible =
              asIntDir(currentSecondProjectionDir).determinant(nextInnerDir) >= 0;
        }
        currentDistance += std::fabs(
            outerLines[static_cast<size_t>(tmpOuterLineNo)]->signedDistance(innerCorner->toFloat()));
      }
      if (currentDistance < minDistance) {
        minDistance = currentDistance;
        firstProjectionDir = currentProjectionDir;
        secondProjectionDir = currentSecondProjectionDir;
      }
    }
    outerLineNo = (outerLineNo == outerCount - 1) ? 0 : outerLineNo + 1;
  }
  if (minDistance == INT_MAX) {
    FRLogger::warn("Simplex.calc_division_lines: division not found");
    return {};
  }
  if (firstProjectionDir->equals(*secondProjectionDir)) {
    return {Line::make(innerCorner, *firstProjectionDir)};
  }
  return {Line::make(innerCorner, *firstProjectionDir),
          Line::make(innerCorner, *secondProjectionDir)};
}

}  // namespace freerouting::geometry::planar
