// Port of app.freerouting.board.optimize.TraceTightenerAnyAngle

#include "freerouting/board/facade/RoutingBoard.hpp"
#include "freerouting/board/model/trace/PolylineTrace.hpp"
#include "freerouting/board/optimize/TraceTightenerImpl.hpp"
#include "freerouting/datastructures/Signum.hpp"
#include "freerouting/geometry/planar/Direction.hpp"
#include "freerouting/geometry/planar/IntOctagon.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/Limits.hpp"
#include "freerouting/geometry/planar/Line.hpp"
#include "freerouting/geometry/planar/Point.hpp"
#include "freerouting/geometry/planar/TileShape.hpp"

#include <algorithm>
#include <cmath>

namespace freerouting::board::optimize {

using namespace geometry::planar;
using datastructures::Signum;
using model::items::Item;
using model::trace::PolylineTrace;
namespace signum = datastructures::signum;

namespace {
bool isIntPoint(const PointPtr& p) { return dynamic_cast<const IntPoint*>(p.get()) != nullptr; }
}  // namespace

PolylinePtr TraceTightenerAnyAngle::pullTight(const PolylinePtr& polyline) {
  PolylinePtr newResult = avoidAcidTraps(polyline);
  PolylinePtr prevResult;
  for (int rounds = 0; newResult != prevResult && !mustStopAfter(rounds); ++rounds) {
    prevResult = newResult;
    PolylinePtr tmp = skipSegmentsOfLength0(prevResult);
    PolylinePtr tmp0 = reduceLines(tmp);
    PolylinePtr tmp1 = skipLines(tmp0);
    PolylinePtr tmp2 = reduceCorners(tmp1);
    PolylinePtr tmp3 = repositionLines(tmp2);
    newResult = smoothenCorners(tmp3);
  }
  return newResult;
}

PolylinePtr TraceTightenerAnyAngle::reduceCorners(const PolylinePtr& polyline) {
  const std::vector<LinePtr>& lines = polyline->lines;
  if (lines.size() < 4) return polyline;
  auto L = [&lines](int i) -> const LinePtr& { return lines.at(static_cast<size_t>(i)); };
  int lastIndex = static_cast<int>(lines.size()) - 4;
  std::vector<LinePtr> newLines(lines.size());
  newLines[0] = lines[0];
  newLines[1] = lines[1];
  auto N = [&newLines](int i) -> LinePtr& { return newLines.at(static_cast<size_t>(i)); };
  int newLineIndex = 1;
  bool polylineChanged = false;
  std::vector<LinePtr> currentLines(3);
  for (int i = 0; i <= lastIndex; i++) {
    bool skipLine = false;
    FloatPoint newA = N(newLineIndex - 1)->intersectionApprox(*N(newLineIndex));
    FloatPoint newB = polyline->cornerApprox(i + 2);
    bool inClipShape = !currentClipShape ||
                       (currentClipShape->contains(newA) && currentClipShape->contains(newB) &&
                        currentClipShape->contains(polyline->cornerApprox(newLineIndex)));
    if (inClipShape) {
      currentLines[1] = Line::make(PointPtr(newA.round()), PointPtr(newB.round()));
      bool ok = true;
      if (newLineIndex == 1) {
        if (!isIntPoint(polyline->firstCorner())) {
          ok = false;
        } else {
          DirectionPtr dir = currentLines[1]->direction();
          currentLines[0] = Line::getInstance(polyline->firstCorner(), *dir->turn45Degree(2));
        }
      } else {
        currentLines[0] = N(newLineIndex - 1);
      }
      if (i == lastIndex) {
        if (!isIntPoint(polyline->lastCorner())) {
          ok = false;
        } else {
          DirectionPtr dir = currentLines[1]->direction();
          currentLines[2] = Line::getInstance(polyline->lastCorner(), *dir->turn45Degree(2));
        }
      } else {
        currentLines[2] = L(i + 3);
      }
      const double checkDist = 100;
      if (ok) {
        FloatPoint checkIs = currentLines[0]->intersectionApprox(*currentLines[1]);
        if (checkIs.distanceSquare(newA) > checkDist) ok = false;
      }
      if (ok) {
        FloatPoint checkIs = currentLines[1]->intersectionApprox(*currentLines[2]);
        if (checkIs.distanceSquare(newB) > checkDist) ok = false;
      }
      if (ok && i == 1 && !isIntPoint(polyline->firstCorner())) {
        PointPtr newCorner = currentLines[0]->intersection(*currentLines[1]);
        if (newCorner->sideOf(*newLines[0]) != polyline->corner(1)->sideOf(*newLines[0])) ok = false;
      }
      if (ok && i == lastIndex - 1 && !isIntPoint(polyline->lastCorner())) {
        PointPtr newCorner = currentLines[1]->intersection(*currentLines[2]);
        if (newCorner->sideOf(*newLines[0]) !=
            polyline->corner(polyline->cornerCount() - 2)->sideOf(*newLines[0])) {
          ok = false;
        }
      }
      PolylinePtr currentPolyline;
      if (ok) {
        FloatPoint skipCorner = N(newLineIndex)->intersectionApprox(*L(i + 2));
        currentPolyline = Polyline::make(currentLines);
        if (currentPolyline->lines.size() != 3) ok = false;
        double lengthBefore = skipCorner.distance(newA) + skipCorner.distance(newB);
        double lengthAfter = currentPolyline->lengthApprox() + 1.5;
        if (lengthAfter >= lengthBefore) ok = false;
      }
      if (ok) skipLine = checkTraceShape(currentPolyline->offsetShape(currentHalfWidth, 0));
    }
    if (skipLine) {
      polylineChanged = true;
      N(newLineIndex) = currentLines[1];
      if (newLineIndex == 1) newLines[0] = currentLines[0];
      if (i == lastIndex) {
        ++newLineIndex;
        N(newLineIndex) = currentLines[2];
      }
      if (board.changedArea) {
        joinChangedArea(newA);
        joinChangedArea(newB);
      }
    } else {
      ++newLineIndex;
      N(newLineIndex) = L(i + 2);
      if (i == lastIndex) {
        ++newLineIndex;
        N(newLineIndex) = L(i + 3);
      }
    }
    if (N(newLineIndex)->isParallel(*N(newLineIndex - 1))) --newLineIndex;
  }
  if (!polylineChanged) return polyline;
  newLines.resize(static_cast<size_t>(newLineIndex + 1));
  return Polyline::make(newLines);
}

PolylinePtr TraceTightenerAnyAngle::smoothenCorners(const PolylinePtr& polyline) {
  if (polyline->lines.size() < 4) return polyline;
  bool polylineChanged = false;
  std::vector<LinePtr> lines = polyline->lines;
  for (int i = 0; i < static_cast<int>(lines.size()) - 3; i++) {
    LinePtr newLine = smoothenCorner(lines, i);
    if (newLine) {
      polylineChanged = true;
      lines.insert(lines.begin() + i + 2, newLine);
      ++i;
    }
  }
  if (!polylineChanged) return polyline;
  return Polyline::make(lines);
}

PolylinePtr TraceTightenerAnyAngle::repositionLines(const PolylinePtr& polyline) {
  if (polyline->lines.size() < 5) return polyline;
  bool polylineChanged = false;
  std::vector<LinePtr> lines = polyline->lines;
  for (int i = 0; i < static_cast<int>(lines.size()) - 4; i++) {
    LinePtr newLine = repositionLine(lines, i);
    if (newLine) {
      polylineChanged = true;
      lines[static_cast<size_t>(i + 2)] = newLine;
      if (lines[static_cast<size_t>(i + 2)]->isParallel(*lines[static_cast<size_t>(i + 1)]) ||
          lines[static_cast<size_t>(i + 2)]->isParallel(*lines[static_cast<size_t>(i + 3)])) {
        break;
      }
    }
  }
  if (!polylineChanged) return polyline;
  return Polyline::make(lines);
}

PolylinePtr TraceTightenerAnyAngle::reduceLines(const PolylinePtr& polyline) {
  if (polyline->lines.size() < 6) return polyline;
  bool polylineChanged = false;
  std::vector<LinePtr> lines = polyline->lines;
  for (int i = 2; i < static_cast<int>(lines.size()) - 2; i++) {
    auto L = [&lines](int k) -> const LinePtr& { return lines.at(static_cast<size_t>(k)); };
    FloatPoint prevCorner = L(i - 2)->intersectionApprox(*L(i - 1));
    FloatPoint nextCorner = L(i + 1)->intersectionApprox(*L(i + 2));
    bool inClipShape = !currentClipShape || (currentClipShape->contains(prevCorner) &&
                                             currentClipShape->contains(nextCorner));
    if (!inClipShape) continue;
    LinePtr translateLine = L(i);
    double prevDist = translateLine->signedDistance(prevCorner);
    double nextDist = translateLine->signedDistance(nextCorner);
    if (signum::of(prevDist) != signum::of(nextDist)) continue;
    double translateDist = std::abs(prevDist) < std::abs(nextDist) ? prevDist : nextDist;
    if (translateDist == 0) continue;
    Side lineSide = translateLine->sideOf(prevCorner);
    LinePtr newLine = translateLine->translate(-translateDist);
    int sign = signum::asInt(translateDist);
    Side newLineSideOfPrevCorner = newLine->sideOf(prevCorner);
    Side newLineSideOfNextCorner = newLine->sideOf(nextCorner);
    while (newLineSideOfPrevCorner == lineSide && newLineSideOfNextCorner == lineSide) {
      translateDist += sign * 0.5;
      newLine = translateLine->translate(-translateDist);
      newLineSideOfPrevCorner = newLine->sideOf(prevCorner);
      newLineSideOfNextCorner = newLine->sideOf(nextCorner);
    }
    int crossedCornersBeforeCount = newLineSideOfPrevCorner != lineSide ? 1 : 0;
    int crossedCornersAfterCount = newLineSideOfNextCorner != lineSide ? 1 : 0;
    if (crossedCornersBeforeCount > 0) {
      if (i < 3) continue;
      FloatPoint prevPrevCorner = L(i - 3)->intersectionApprox(*L(i - 2));
      if (newLine->sideOf(prevPrevCorner) != lineSide) continue;
    }
    if (crossedCornersAfterCount > 0) {
      if (i >= static_cast<int>(lines.size()) - 3) continue;
      FloatPoint nextNextCorner = L(i + 2)->intersectionApprox(*L(i + 3));
      if (newLine->sideOf(nextNextCorner) != lineSide) continue;
    }
    int keepBeforeInd = i - crossedCornersBeforeCount;
    std::vector<LinePtr> currentLines(lines.begin(), lines.begin() + keepBeforeInd);
    currentLines.push_back(newLine);
    currentLines.insert(currentLines.end(), lines.begin() + i + 1 + crossedCornersAfterCount,
                        lines.end());
    PolylinePtr tmp = Polyline::make(currentLines);
    bool checkOk = false;
    if (tmp->lines.size() == currentLines.size()) {
      checkOk = checkTraceShape(tmp->offsetShape(currentHalfWidth, keepBeforeInd - 1));
    }
    if (checkOk) {
      if (board.changedArea) {
        joinChangedArea(prevCorner);
        joinChangedArea(nextCorner);
      }
      polylineChanged = true;
      lines = std::move(currentLines);
      --i;
    }
  }
  if (!polylineChanged) return polyline;
  return Polyline::make(lines);
}

LinePtr TraceTightenerAnyAngle::smoothenCorner(const std::vector<LinePtr>& lines, int startNo) {
  if (static_cast<int>(lines.size()) - startNo < 4) return nullptr;
  auto L = [&lines](int i) -> const LinePtr& { return lines.at(static_cast<size_t>(i)); };
  FloatPoint currentCorner = L(startNo + 1)->intersectionApprox(*L(startNo + 2));
  if (currentClipShape && !currentClipShape->contains(currentCorner)) return nullptr;
  double cosinusAngle = L(startNo + 1)->cosAngle(*L(startNo + 2));
  if (cosinusAngle > c_max_cos_angle) return nullptr;
  FloatPoint prevCorner = L(startNo)->intersectionApprox(*L(startNo + 1));
  FloatPoint nextCorner = L(startNo + 2)->intersectionApprox(*L(startNo + 3));
  DirectionPtr prevDir = L(startNo + 1)->direction();
  DirectionPtr nextDir = L(startNo + 2)->direction();
  DirectionPtr middleDir = prevDir->middleApprox(*nextDir);
  LinePtr translateLine = Line::getInstance(currentCorner.round(), *middleDir);
  double prevDist = translateLine->signedDistance(prevCorner);
  double nextDist = translateLine->signedDistance(nextCorner);
  FloatPoint nearestPoint;
  double maxTranslateDist;
  if (std::abs(prevDist) < std::abs(nextDist)) {
    nearestPoint = prevCorner;
    maxTranslateDist = prevDist;
  } else {
    nearestPoint = nextCorner;
    maxTranslateDist = nextDist;
  }
  if (std::abs(maxTranslateDist) < 1) return nullptr;
  std::vector<LinePtr> currentLines(lines.begin(), lines.begin() + startNo + 2);
  currentLines.push_back(nullptr);
  currentLines.insert(currentLines.end(), lines.begin() + startNo + 2, lines.end());
  double translateDist = maxTranslateDist;
  double deltaDist = maxTranslateDist;
  Side sideOfNearestPoint = translateLine->sideOf(nearestPoint);
  int sign = signum::asInt(maxTranslateDist);
  LinePtr result;
  while (std::abs(deltaDist) > minTranslateDist) {
    bool checkOk = false;
    LinePtr newLine = translateLine->translate(-translateDist);
    Side newLineSideOfNearestPoint = newLine->sideOf(nearestPoint);
    if (newLineSideOfNearestPoint == sideOfNearestPoint ||
        newLineSideOfNearestPoint == Side::COLLINEAR) {
      currentLines[static_cast<size_t>(startNo + 2)] = newLine;
      PolylinePtr tmp = Polyline::make(currentLines);
      if (tmp->lines.size() == currentLines.size()) {
        checkOk = checkTraceShape(tmp->offsetShape(currentHalfWidth, startNo + 1));
      }
      deltaDist /= 2;
      if (checkOk) {
        result = currentLines[static_cast<size_t>(startNo + 2)];
        if (translateDist == maxTranslateDist) break;
        translateDist += deltaDist;
      } else {
        translateDist -= deltaDist;
      }
    } else {
      double shortenValue = sign * 0.5;
      maxTranslateDist -= shortenValue;
      translateDist -= shortenValue;
      deltaDist -= shortenValue;
    }
  }
  if (!result) return nullptr;
  if (board.changedArea) {
    auto C = [&currentLines](int i) -> const Line& { return *currentLines.at(static_cast<size_t>(i)); };
    joinChangedArea(C(startNo).intersectionApprox(C(startNo + 1)));
    joinChangedArea(C(startNo + 3).intersectionApprox(C(startNo + 4)));
  }
  return result;
}

LinePtr TraceTightenerAnyAngle::repositionLine(const std::vector<LinePtr>& lines, int startNo) {
  const int lineCount = static_cast<int>(lines.size());
  if (lineCount - startNo < 5) return nullptr;
  auto L = [&lines](int i) -> const LinePtr& { return lines.at(static_cast<size_t>(i)); };
  if (currentClipShape) {
    for (int i = 1; i < 3; i++) {
      FloatPoint currentCorner = L(startNo + i)->intersectionApprox(*L(startNo + i + 1));
      if (!currentClipShape->contains(currentCorner)) return nullptr;
    }
  }
  LinePtr translateLine = L(startNo + 2);
  FloatPoint prevCorner = L(startNo)->intersectionApprox(*L(startNo + 1));
  FloatPoint nextCorner = L(startNo + 3)->intersectionApprox(*L(startNo + 4));
  double prevDist = translateLine->signedDistance(prevCorner);
  int cornersSkippedBefore = 0;
  int cornersSkippedAfter = 0;
  const double epsilon = 0.001;
  while (std::abs(prevDist) < epsilon) {
    ++cornersSkippedBefore;
    int currentNo = startNo - cornersSkippedBefore;
    if (currentNo < 0) return nullptr;
    prevCorner = L(currentNo)->intersectionApprox(*L(currentNo + 1));
    prevDist = translateLine->signedDistance(prevCorner);
  }
  double nextDist = translateLine->signedDistance(nextCorner);
  while (std::abs(nextDist) < epsilon) {
    ++cornersSkippedAfter;
    int currentNo = startNo + 3 + cornersSkippedAfter;
    if (currentNo >= lineCount - 2) return nullptr;
    nextCorner = L(currentNo)->intersectionApprox(*L(currentNo + 1));
    nextDist = translateLine->signedDistance(nextCorner);
  }
  if (signum::of(prevDist) != signum::of(nextDist)) return nullptr;
  FloatPoint nearestPoint;
  double maxTranslateDist;
  if (std::abs(prevDist) < std::abs(nextDist)) {
    nearestPoint = prevCorner;
    maxTranslateDist = prevDist;
  } else {
    nearestPoint = nextCorner;
    maxTranslateDist = nextDist;
  }
  // Java copies all lines except index startNo + 2, which is set in the loop.
  std::vector<LinePtr> currentLines = lines;
  currentLines[static_cast<size_t>(startNo + 2)] = nullptr;
  auto C = [&currentLines](int i) -> LinePtr& { return currentLines.at(static_cast<size_t>(i)); };
  double translateDist = maxTranslateDist;
  double deltaDist = maxTranslateDist;
  Side sideOfNearestPoint = translateLine->sideOf(nearestPoint);
  int sign = signum::asInt(maxTranslateDist);
  LinePtr result;
  bool firstTime = true;
  while (firstTime || std::abs(deltaDist) > minTranslateDist) {
    bool checkOk = false;
    LinePtr newLine = translateLine->translate(-translateDist);
    if (firstTime && std::abs(translateDist) < 1) {
      if (newLine->equals(*translateLine)) {
        IntPointPtr roundedNearestPoint = nearestPoint.round();
        if (nearestPoint.distance(roundedNearestPoint->toFloat()) < std::abs(translateDist)) {
          newLine = Line::getInstance(roundedNearestPoint, *translateLine->direction());
        }
        firstTime = false;
      }
      if (newLine->equals(*translateLine)) return nullptr;
    }
    Side newLineSideOfNearestPoint = newLine->sideOf(nearestPoint);
    if (newLineSideOfNearestPoint == sideOfNearestPoint ||
        newLineSideOfNearestPoint == Side::COLLINEAR) {
      firstTime = false;
      C(startNo + 2) = newLine;
      LinePtr prevTranslatedLine = newLine;
      for (int i = 0; i < cornersSkippedBefore; i++) {
        int prevLineNo = startNo + 1 - cornersSkippedBefore;
        FloatPoint currentPrevCorner = prevTranslatedLine->intersectionApprox(*C(prevLineNo));
        const LinePtr& currentTranslateLine = L(startNo + 1 - i);
        double currentTranslateDist = currentTranslateLine->signedDistance(currentPrevCorner);
        prevTranslatedLine = currentTranslateLine->translate(-currentTranslateDist);
        C(startNo + 1 - i) = prevTranslatedLine;
      }
      prevTranslatedLine = newLine;
      for (int i = 0; i < cornersSkippedAfter; i++) {
        int nextLineNo = startNo + 3 + cornersSkippedAfter;
        FloatPoint currentNextCorner = prevTranslatedLine->intersectionApprox(*C(nextLineNo));
        const LinePtr& currentTranslateLine = L(startNo + 3 + i);
        double currentTranslateDist = currentTranslateLine->signedDistance(currentNextCorner);
        prevTranslatedLine = currentTranslateLine->translate(-currentTranslateDist);
        C(startNo + 3 + i) = prevTranslatedLine;
      }
      PolylinePtr tmp = Polyline::make(currentLines);
      if (tmp->lines.size() == currentLines.size()) {
        checkOk = checkTraceShape(tmp->offsetShape(currentHalfWidth, startNo + 1));
      }
      deltaDist /= 2;
      if (checkOk) {
        result = C(startNo + 2);
        if (translateDist == maxTranslateDist) break;
        translateDist += deltaDist;
      } else {
        translateDist -= deltaDist;
      }
    } else {
      double shortenValue = sign * 0.5;
      maxTranslateDist -= shortenValue;
      translateDist -= shortenValue;
      deltaDist -= shortenValue;
    }
  }
  if (!result) return nullptr;
  if (board.changedArea) {
    joinChangedArea(C(startNo)->intersectionApprox(*C(startNo + 1)));
    joinChangedArea(C(startNo + 3)->intersectionApprox(*C(startNo + 4)));
  }
  return result;
}

PolylinePtr TraceTightenerAnyAngle::skipLines(const PolylinePtr& polyline) {
  const int lineCount = static_cast<int>(polyline->lines.size());
  auto L = [&polyline](int i) -> const LinePtr& { return polyline->lines.at(static_cast<size_t>(i)); };
  for (int i = 1; i < lineCount - 3; i++) {
    for (int j = 0; j <= 1; j++) {
      FloatPoint corner1;
      FloatPoint corner2;
      LinePtr currentLine;
      if (j == 0) {
        currentLine = L(i + 2);
        corner1 = polyline->cornerApprox(i);
        corner2 = polyline->cornerApprox(i - 1);
      } else {
        currentLine = L(i);
        corner1 = polyline->cornerApprox(i + 1);
        corner2 = polyline->cornerApprox(i + 2);
      }
      bool inClipShape = !currentClipShape ||
                         (currentClipShape->contains(corner1) && currentClipShape->contains(corner2));
      if (!inClipShape) continue;
      Side side1 = currentLine->sideOf(corner1);
      Side side2 = currentLine->sideOf(corner2);
      if (side1 != side2) {
        PolylinePtr reducedPolyline = polyline->skipLines(i + 1, i + 1);
        if (static_cast<int>(reducedPolyline->lines.size()) == lineCount - 1) {
          int shapeIndex = i - 1;
          if (j == 0) ++shapeIndex;
          if (checkTraceShape(reducedPolyline->offsetShape(currentHalfWidth, shapeIndex))) {
            if (board.changedArea) {
              joinChangedArea(corner1);
              joinChangedArea(corner2);
            }
            return reducedPolyline;
          }
        }
      }
      if (i >= lineCount - 4) break;
      FloatPoint corner3 = j == 1 ? polyline->cornerApprox(i + 3) : polyline->cornerApprox(i + 1);
      if (currentClipShape && !currentClipShape->contains(corner3)) continue;
      if (j == 0) {
        currentLine = L(i + 3);
        side1 = currentLine->sideOf(corner1);
        side2 = currentLine->sideOf(corner2);
      } else {
        side1 = currentLine->sideOf(corner3);
      }
      if (side1 != side2) {
        PolylinePtr reducedPolyline = polyline->skipLines(i + 1, i + 2);
        if (static_cast<int>(reducedPolyline->lines.size()) == lineCount - 2) {
          int shapeIndex = i - 1;
          if (j == 0) ++shapeIndex;
          if (checkTraceShape(reducedPolyline->offsetShape(currentHalfWidth, shapeIndex))) {
            if (board.changedArea) {
              joinChangedArea(corner1);
              joinChangedArea(corner2);
              joinChangedArea(corner3);
            }
            return reducedPolyline;
          }
        }
      }
    }
  }
  return polyline;
}

namespace {

struct OtherTraceInfo {
  bool acuteAngle = false;
  bool bend = false;
  FloatPoint otherTraceCornerApprox;
  LinePtr otherTraceLine;
  LinePtr otherPrevTraceLine;
  Side prevCornerSide = Side::COLLINEAR;
};

/// The contact loop of smoothenStart/EndCornerAtTrace; false where Java returns null. At the end
/// corner Java only looks at contact traces with more than 2 corners.
bool collectOtherTraceAnyAngle(PolylineTrace& trace, bool atStart, const PointPtr& currentEndCorner,
                               const PointPtr& currentPrevEndCorner, const Direction& lineDirection,
                               const Direction& prevLineDirection, const Polyline& tracePolyline,
                               OtherTraceInfo& info) {
  model::items::ItemSet contactList = atStart ? trace.getStartContacts() : trace.getEndContacts();
  for (Item* currentContact : contactList) {
    auto* contactTrace = dynamic_cast<PolylineTrace*>(currentContact);
    if (contactTrace == nullptr || currentContact->isShoveFixed()) return false;
    const Polyline& contactTracePolyline = *contactTrace->polyline();
    if (!atStart && contactTracePolyline.cornerCount() <= 2) continue;
    FloatPoint currentOtherTraceCornerApprox;
    LinePtr currentOtherTraceLine;
    LinePtr currentOtherPrevTraceLine;
    if (contactTracePolyline.firstCorner()->equals(*currentEndCorner)) {
      currentOtherTraceCornerApprox = contactTracePolyline.cornerApprox(1);
      currentOtherTraceLine = contactTracePolyline.lines.at(1);
      currentOtherPrevTraceLine = contactTracePolyline.lines.at(2);
    } else if (contactTracePolyline.lastCorner()->equals(*currentEndCorner)) {
      int currentCornerNo = contactTracePolyline.cornerCount() - 2;
      currentOtherTraceCornerApprox = contactTracePolyline.cornerApprox(currentCornerNo);
      currentOtherTraceLine =
          contactTracePolyline.lines.at(static_cast<size_t>(currentCornerNo + 1))->opposite();
      currentOtherPrevTraceLine = contactTracePolyline.lines.at(static_cast<size_t>(currentCornerNo));
    } else {
      return false;
    }
    Side currentPrevCornerSide = currentPrevEndCorner->sideOf(*currentOtherTraceLine);
    Signum currentProjection = lineDirection.projection(*currentOtherTraceLine->direction());
    bool otherTraceFound = false;
    if (currentProjection == Signum::POSITIVE && currentPrevCornerSide != Side::COLLINEAR) {
      info.acuteAngle = true;
      otherTraceFound = true;
    } else if (currentProjection == Signum::ZERO && tracePolyline.cornerCount() > 2) {
      if (prevLineDirection.projection(*currentOtherTraceLine->direction()) == Signum::POSITIVE) {
        info.bend = true;
        otherTraceFound = true;
      }
    }
    if (otherTraceFound) {
      info.otherTraceCornerApprox = currentOtherTraceCornerApprox;
      info.otherTraceLine = currentOtherTraceLine;
      info.prevCornerSide = currentPrevCornerSide;
      info.otherPrevTraceLine = currentOtherPrevTraceLine;
    }
  }
  return true;
}

}  // namespace

PolylinePtr TraceTightenerAnyAngle::smoothenStartCornerAtTrace(PolylineTrace& trace) {
  PolylinePtr tracePolyline = trace.polyline();
  const std::vector<LinePtr>& traceLines = tracePolyline->lines;
  PointPtr currentEndCorner = tracePolyline->corner(0);
  if (currentClipShape && currentClipShape->isOutside(*currentEndCorner)) return nullptr;
  PointPtr currentPrevEndCorner = tracePolyline->corner(1);
  bool skipShortSegment =
      !isIntPoint(currentEndCorner) &&
      currentEndCorner->toFloat().distanceSquare(currentPrevEndCorner->toFloat()) < SKIP_LENGTH;
  int startLineNo = 1;
  if (skipShortSegment) {
    if (tracePolyline->cornerCount() < 3) return nullptr;
    currentPrevEndCorner = tracePolyline->corner(2);
    ++startLineNo;
  }
  DirectionPtr lineDirection = traceLines.at(static_cast<size_t>(startLineNo))->direction();
  DirectionPtr prevLineDirection = traceLines.at(static_cast<size_t>(startLineNo + 1))->direction();
  OtherTraceInfo info;
  if (!collectOtherTraceAnyAngle(trace, true, currentEndCorner, currentPrevEndCorner,
                                 *lineDirection, *prevLineDirection, *tracePolyline, info)) {
    return nullptr;
  }
  int diff = skipShortSegment ? 0 : 1;
  if (info.acuteAngle) {
    DirectionPtr newLineDir = info.prevCornerSide == Side::ON_THE_LEFT
                                  ? info.otherTraceLine->direction()->turn45Degree(2)
                                  : info.otherTraceLine->direction()->turn45Degree(6);
    LinePtr translateLine = Line::getInstance(currentEndCorner->toFloat().round(), *newLineDir);
    double translateDist = (Limits::sqrt2 - 1) * currentHalfWidth;
    double prevCornerDist = std::abs(translateLine->signedDistance(currentPrevEndCorner->toFloat()));
    double otherDist = std::abs(translateLine->signedDistance(info.otherTraceCornerApprox));
    translateDist = std::min(translateDist, prevCornerDist);
    translateDist = std::min(translateDist, otherDist);
    if (translateDist >= getMinContactChamferRoom()) {
      translateDist = std::max(translateDist - 1, 1.0);
      if (translateLine->sideOf(*currentPrevEndCorner) == Side::ON_THE_LEFT) {
        translateDist = -translateDist;
      }
      LinePtr addLine = translateLine->translate(translateDist);
      std::vector<LinePtr> newLines{info.otherTraceLine, addLine};
      newLines.insert(newLines.end(), traceLines.begin() + (2 - diff), traceLines.end());
      return Polyline::make(newLines);
    }
  } else if (info.bend) {
    std::vector<LinePtr> checkLineArr{info.otherPrevTraceLine, info.otherTraceLine};
    checkLineArr.insert(checkLineArr.end(), traceLines.begin() + (2 - diff), traceLines.end());
    LinePtr newLine = repositionLine(checkLineArr, 0);
    if (newLine) {
      std::vector<LinePtr> newLines{info.otherTraceLine, newLine};
      newLines.insert(newLines.end(), traceLines.begin() + 2, traceLines.end());
      return Polyline::make(newLines);
    }
  }
  return nullptr;
}

PolylinePtr TraceTightenerAnyAngle::smoothenEndCornerAtTrace(PolylineTrace& trace) {
  PolylinePtr tracePolyline = trace.polyline();
  const std::vector<LinePtr>& traceLines = tracePolyline->lines;
  const int lineCount = static_cast<int>(traceLines.size());
  PointPtr currentEndCorner = tracePolyline->lastCorner();
  if (currentClipShape && currentClipShape->isOutside(*currentEndCorner)) return nullptr;
  PointPtr currentPrevEndCorner = tracePolyline->corner(tracePolyline->cornerCount() - 2);
  bool skipShortSegment =
      !isIntPoint(currentEndCorner) &&
      currentEndCorner->toFloat().distanceSquare(currentPrevEndCorner->toFloat()) < SKIP_LENGTH;
  int endLineNo = lineCount - 2;
  if (skipShortSegment) {
    if (tracePolyline->cornerCount() < 3) return nullptr;
    currentPrevEndCorner = tracePolyline->corner(tracePolyline->cornerCount() - 3);
    --endLineNo;
  }
  // Java uses the same line for both directions here.
  DirectionPtr lineDirection = traceLines.at(static_cast<size_t>(endLineNo))->direction()->opposite();
  DirectionPtr prevLineDirection = traceLines.at(static_cast<size_t>(endLineNo))->direction()->opposite();
  OtherTraceInfo info;
  if (!collectOtherTraceAnyAngle(trace, false, currentEndCorner, currentPrevEndCorner,
                                 *lineDirection, *prevLineDirection, *tracePolyline, info)) {
    return nullptr;
  }
  int newLineCount = lineCount + 1;
  int diff = 0;
  if (skipShortSegment) {
    --newLineCount;
    ++diff;
  }
  if (info.acuteAngle) {
    DirectionPtr newLineDir = info.prevCornerSide == Side::ON_THE_LEFT
                                  ? info.otherTraceLine->direction()->turn45Degree(6)
                                  : info.otherTraceLine->direction()->turn45Degree(2);
    LinePtr translateLine = Line::getInstance(currentEndCorner->toFloat().round(), *newLineDir);
    double translateDist = (Limits::sqrt2 - 1) * currentHalfWidth;
    double prevCornerDist = std::abs(translateLine->signedDistance(currentPrevEndCorner->toFloat()));
    double otherDist = std::abs(translateLine->signedDistance(info.otherTraceCornerApprox));
    translateDist = std::min(translateDist, prevCornerDist);
    translateDist = std::min(translateDist, otherDist);
    if (translateDist >= getMinContactChamferRoom()) {
      translateDist = std::max(translateDist - 1, 1.0);
      if (translateLine->sideOf(*currentPrevEndCorner) == Side::ON_THE_LEFT) {
        translateDist = -translateDist;
      }
      LinePtr addLine = translateLine->translate(translateDist);
      // Java: copy lines[0 .. lineCount-2] into an array of newLineCount, then overwrite the last
      // two entries.
      std::vector<LinePtr> newLines(static_cast<size_t>(newLineCount));
      std::copy(traceLines.begin(), traceLines.end() - 1, newLines.begin());
      newLines[static_cast<size_t>(newLineCount - 2)] = addLine;
      newLines[static_cast<size_t>(newLineCount - 1)] = info.otherTraceLine;
      return Polyline::make(newLines);
    }
  } else if (info.bend) {
    std::vector<LinePtr> checkLineArr(traceLines.begin() + diff,
                                      traceLines.begin() + diff + (newLineCount - 2));
    checkLineArr.push_back(info.otherTraceLine);
    checkLineArr.push_back(info.otherPrevTraceLine);
    LinePtr newLine = repositionLine(checkLineArr, newLineCount - 5);
    if (newLine) {
      std::vector<LinePtr> newLines(traceLines.begin(), traceLines.end() - 2);
      newLines.push_back(newLine);
      newLines.push_back(info.otherTraceLine);
      return Polyline::make(newLines);
    }
  }
  return nullptr;
}

}  // namespace freerouting::board::optimize
