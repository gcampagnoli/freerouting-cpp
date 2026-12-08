// Port of app.freerouting.board.optimize.TraceTightener45

#include "freerouting/board/facade/RoutingBoard.hpp"
#include "freerouting/board/model/trace/PolylineTrace.hpp"
#include "freerouting/board/optimize/TraceTightenerImpl.hpp"
#include "freerouting/datastructures/Signum.hpp"
#include "freerouting/geometry/planar/Direction.hpp"
#include "freerouting/geometry/planar/IntDirection.hpp"
#include "freerouting/geometry/planar/IntOctagon.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/Limits.hpp"
#include "freerouting/geometry/planar/Line.hpp"
#include "freerouting/geometry/planar/Point.hpp"
#include "freerouting/geometry/planar/TileShape.hpp"
#include "freerouting/geometry/planar/Vector.hpp"
#include "freerouting/java_compat.hpp"

#include <algorithm>
#include <array>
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

PolylinePtr TraceTightener45::pullTight(const PolylinePtr& polyline) {
  PolylinePtr newResult = avoidAcidTraps(polyline);
  PolylinePtr prevResult;
  for (int rounds = 0; newResult != prevResult && !mustStopAfter(rounds); ++rounds) {
    prevResult = newResult;
    PolylinePtr tmp1 = reduceCorners(prevResult);
    PolylinePtr tmp2 = smoothenCorners(tmp1);
    newResult = repositionLines(tmp2);
  }
  return newResult;
}

PolylinePtr TraceTightener45::reduceCorners(const PolylinePtr& polyline) {
  const int lineCount = static_cast<int>(polyline->lines.size());
  if (lineCount <= 4) return polyline;
  std::array<PointPtr, 4> currentCorner;
  for (int i = 0; i < 4; i++) {
    currentCorner[static_cast<size_t>(i)] = polyline->corner(i);
    if (!isIntPoint(currentCorner[static_cast<size_t>(i)])) return polyline;
  }
  std::array<bool, 4> inClip{};
  for (int i = 0; i < 4; i++) {
    inClip[static_cast<size_t>(i)] =
        !currentClipShape || !currentClipShape->isOutside(*currentCorner[static_cast<size_t>(i)]);
  }
  bool polylineChanged = false;
  int newCornerCount = 1;
  std::vector<PointPtr> newCorners(static_cast<size_t>(lineCount - 3));
  newCorners[0] = currentCorner[0];
  std::vector<PointPtr> currentCheckPoints(2);
  PointPtr newCorner;
  int cornerIndex = 3;
  while (cornerIndex < lineCount - 1) {
    currentCorner[3] = polyline->corner(cornerIndex);
    if (!isIntPoint(currentCorner[3])) return polyline;
    if (currentCorner[1]->equals(*currentCorner[2]) ||
        (cornerIndex < lineCount - 2 &&
         currentCorner[3]->sideOf(*currentCorner[1], *currentCorner[2]) == Side::COLLINEAR)) {
      ++cornerIndex;
      currentCorner[2] = currentCorner[3];
      inClip[2] = inClip[3];
      if (cornerIndex < lineCount - 1) {
        currentCorner[3] = polyline->corner(cornerIndex);
        if (!isIntPoint(currentCorner[3])) return polyline;
      }
      polylineChanged = true;
    }
    inClip[3] = !currentClipShape || !currentClipShape->isOutside(*currentCorner[3]);
    bool cornerRemoved = false;
    if (inClip[1] && inClip[2] && inClip[3]) {
      VectorPtr delta = currentCorner[3]->differenceBy(*currentCorner[2]);
      newCorner = currentCorner[1]->translateBy(*delta);
      if (currentCorner[3]->equals(*currentCorner[2])) {
        cornerRemoved = true;
      } else if (newCorner->sideOf(*currentCorner[0], *currentCorner[1]) == Side::COLLINEAR) {
        currentCheckPoints[0] = newCorner;
        currentCheckPoints[1] = currentCorner[1];
        PolylinePtr checkPolyline = Polyline::make(currentCheckPoints);
        if (checkPolyline->lines.size() == 3) {
          if (checkTraceShape(checkPolyline->offsetShape(currentHalfWidth, 0))) {
            currentCheckPoints[1] = currentCorner[3];
            if (currentCheckPoints[0]->equals(*currentCheckPoints[1])) {
              cornerRemoved = true;
            } else {
              checkPolyline = Polyline::make(currentCheckPoints);
              if (checkPolyline->lines.size() == 3) {
                cornerRemoved = checkTraceShape(checkPolyline->offsetShape(currentHalfWidth, 0));
              } else {
                cornerRemoved = true;
              }
            }
          }
        } else {
          cornerRemoved = true;
        }
      }
    }
    if (!cornerRemoved && inClip[0] && inClip[1] && inClip[2]) {
      VectorPtr delta = currentCorner[0]->differenceBy(*currentCorner[1]);
      newCorner = currentCorner[2]->translateBy(*delta);
      if (currentCorner[0]->equals(*currentCorner[1])) {
        cornerRemoved = true;
      } else if (newCorner->sideOf(*currentCorner[2], *currentCorner[3]) == Side::COLLINEAR) {
        currentCheckPoints[0] = newCorner;
        currentCheckPoints[1] = currentCorner[0];
        PolylinePtr checkPolyline = Polyline::make(currentCheckPoints);
        if (checkPolyline->lines.size() == 3) {
          if (checkTraceShape(checkPolyline->offsetShape(currentHalfWidth, 0))) {
            currentCheckPoints[1] = currentCorner[2];
            checkPolyline = Polyline::make(currentCheckPoints);
            if (checkPolyline->lines.size() == 3) {
              cornerRemoved = checkTraceShape(checkPolyline->offsetShape(currentHalfWidth, 0));
            } else {
              cornerRemoved = true;
            }
          }
        } else {
          cornerRemoved = true;
        }
      }
    }
    if (cornerRemoved) {
      polylineChanged = true;
      currentCorner[1] = newCorner;
      inClip[1] = !currentClipShape || !currentClipShape->isOutside(*currentCorner[1]);
      if (board.changedArea) {
        joinChangedArea(newCorner->toFloat());
        joinChangedArea(currentCorner[1]->toFloat());
        joinChangedArea(currentCorner[2]->toFloat());
      }
    } else {
      newCorners.at(static_cast<size_t>(newCornerCount)) = currentCorner[1];
      ++newCornerCount;
      currentCorner[0] = currentCorner[1];
      currentCorner[1] = currentCorner[2];
      inClip[0] = inClip[1];
      inClip[1] = inClip[2];
    }
    currentCorner[2] = currentCorner[3];
    inClip[2] = inClip[3];
    ++cornerIndex;
  }
  if (!polylineChanged) return polyline;
  std::vector<PointPtr> adjustedCorners(newCorners.begin(), newCorners.begin() + newCornerCount);
  adjustedCorners.push_back(currentCorner[1]);
  adjustedCorners.push_back(currentCorner[2]);
  return Polyline::make(adjustedCorners);
}

PolylinePtr TraceTightener45::smoothenCorners(const PolylinePtr& polyline) {
  PolylinePtr result = polyline;
  bool polylineChanged = true;
  while (polylineChanged) {
    if (result->lines.size() < 4) return result;
    polylineChanged = false;
    std::vector<LinePtr> lines = result->lines;
    for (int i = 1; i < static_cast<int>(lines.size()) - 2; i++) {
      DirectionPtr d1 = lines[static_cast<size_t>(i)]->direction();
      DirectionPtr d2 = lines[static_cast<size_t>(i + 1)]->direction();
      if (d1->isMultipleOf45Degree() && d2->isMultipleOf45Degree() &&
          d1->projection(*d2) != Signum::POSITIVE) {
        LinePtr newLine = smoothenCorner(lines, i);
        if (!newLine) newLine = smoothenSharpCorner(lines, i);
        if (newLine) {
          polylineChanged = true;
          lines.insert(lines.begin() + i + 1, newLine);
          ++i;
        }
      }
    }
    if (polylineChanged) result = Polyline::make(lines);
  }
  return result;
}

LinePtr TraceTightener45::smoothenSharpCorner(const std::vector<LinePtr>& lines, int no) {
  auto L = [&lines](int i) -> const Line& { return *lines.at(static_cast<size_t>(i)); };
  FloatPoint currentCorner = L(no).intersectionApprox(L(no + 1));
  if (currentCorner.x != static_cast<double>(javaDoubleToInt(currentCorner.x))) {
    LinePtr result = smoothenNonIntegerCorner(lines, no);
    if (result) return result;
  }
  FloatPoint prevCorner = L(no).intersectionApprox(L(no - 1));
  FloatPoint nextCorner = L(no + 1).intersectionApprox(L(no + 2));
  DirectionPtr prevDir = L(no).direction();
  DirectionPtr nextDir = L(no + 1).direction();
  DirectionPtr newLineDir = Direction::getInstance(*prevDir->getVector()->add(*nextDir->getVector()));
  LinePtr translateLine = Line::getInstance(currentCorner.round(), *newLineDir);
  double translateDist = (Limits::sqrt2 - 1) * currentHalfWidth;
  double prevDist = std::abs(translateLine->signedDistance(prevCorner));
  double nextDist = std::abs(translateLine->signedDistance(nextCorner));
  translateDist = std::min(translateDist, prevDist);
  translateDist = std::min(translateDist, nextDist);
  if (translateDist < 0.99) return nullptr;
  translateDist = std::max(translateDist - 1, 1.0);
  if (translateLine->sideOf(nextCorner) == Side::ON_THE_LEFT) translateDist = -translateDist;
  LinePtr result = translateLine->translate(translateDist);
  joinChangedArea(currentCorner);
  return result;
}

LinePtr TraceTightener45::smoothenNonIntegerCorner(const std::vector<LinePtr>& lines, int no) {
  const Line& prevLine = *lines.at(static_cast<size_t>(no));
  const Line& nextLine = *lines.at(static_cast<size_t>(no + 1));
  if (prevLine.isEqualOrOpposite(nextLine)) return nullptr;
  if (!(prevLine.isDiagonal() && nextLine.isDiagonal())) return nullptr;
  FloatPoint currentCorner = prevLine.intersectionApprox(nextLine);
  FloatPoint prevCorner = prevLine.intersectionApprox(*lines.at(static_cast<size_t>(no - 1)));
  FloatPoint nextCorner = nextLine.intersectionApprox(*lines.at(static_cast<size_t>(no + 2)));
  int newX = 0;
  int newY = 0;
  bool newLineIsVertical = false;
  bool newLineIsHorizontal = false;
  if (prevCorner.x > currentCorner.x && nextCorner.x > currentCorner.x) {
    newX = javaDoubleToInt(std::ceil(currentCorner.x));
    newY = javaDoubleToInt(std::ceil(currentCorner.y));
    newLineIsVertical = true;
  } else if (prevCorner.x < currentCorner.x && nextCorner.x < currentCorner.x) {
    newX = javaDoubleToInt(std::floor(currentCorner.x));
    newY = javaDoubleToInt(std::floor(currentCorner.y));
    newLineIsVertical = true;
  } else if (prevCorner.y > currentCorner.y && nextCorner.y > currentCorner.y) {
    newX = javaDoubleToInt(std::ceil(currentCorner.x));
    newY = javaDoubleToInt(std::ceil(currentCorner.y));
    newLineIsHorizontal = true;
  } else if (prevCorner.y < currentCorner.y && nextCorner.y < currentCorner.y) {
    newX = javaDoubleToInt(std::floor(currentCorner.x));
    newY = javaDoubleToInt(std::floor(currentCorner.y));
    newLineIsHorizontal = true;
  }
  DirectionPtr newLineDir;
  if (newLineIsVertical) {
    newLineDir = prevCorner.y < nextCorner.y ? DirectionPtr(Direction::UP()) : DirectionPtr(Direction::DOWN());
  } else if (newLineIsHorizontal) {
    newLineDir =
        prevCorner.x < nextCorner.x ? DirectionPtr(Direction::RIGHT()) : DirectionPtr(Direction::LEFT());
  } else {
    return nullptr;
  }
  PointPtr lineA = IntPoint::make(newX, newY);
  return Line::make(lineA, *newLineDir);
}

LinePtr TraceTightener45::smoothenCorner(const std::vector<LinePtr>& lines, int no) {
  auto L = [&lines](int i) -> const LinePtr& { return lines.at(static_cast<size_t>(i)); };
  FloatPoint prevCorner = L(no)->intersectionApprox(*L(no - 1));
  FloatPoint currentCorner = L(no)->intersectionApprox(*L(no + 1));
  FloatPoint nextCorner = L(no + 1)->intersectionApprox(*L(no + 2));
  DirectionPtr prevDir = L(no)->direction();
  DirectionPtr nextDir = L(no + 1)->direction();
  DirectionPtr newLineDir = Direction::getInstance(*prevDir->getVector()->add(*nextDir->getVector()));
  LinePtr translateLine = Line::getInstance(currentCorner.round(), *newLineDir);
  double prevDist = std::abs(translateLine->signedDistance(prevCorner));
  double nextDist = std::abs(translateLine->signedDistance(nextCorner));
  if (prevDist == 0 || nextDist == 0) return nullptr;
  double maxTranslateDist;
  FloatPoint nearestCorner;
  if (prevDist <= nextDist) {
    maxTranslateDist = prevDist;
    nearestCorner = prevCorner;
  } else {
    maxTranslateDist = nextDist;
    nearestCorner = nextCorner;
  }
  if (maxTranslateDist < 1) return nullptr;
  maxTranslateDist = std::max(maxTranslateDist - 1, 1.0);
  if (translateLine->sideOf(nextCorner) == Side::ON_THE_LEFT) maxTranslateDist = -maxTranslateDist;
  std::vector<LinePtr> checkLines(3);
  checkLines[0] = L(no);
  checkLines[2] = L(no + 1);
  double translateDist = maxTranslateDist;
  double deltaDist = maxTranslateDist;
  Side sideOfNearestCorner = translateLine->sideOf(nearestCorner);
  int sign = signum::asInt(maxTranslateDist);
  LinePtr result;
  while (std::abs(deltaDist) > minTranslateDist) {
    bool checkOk = false;
    LinePtr newLine = translateLine->translate(translateDist);
    Side newLineSideOfNearestCorner = newLine->sideOf(nearestCorner);
    if (newLineSideOfNearestCorner == sideOfNearestCorner ||
        newLineSideOfNearestCorner == Side::COLLINEAR) {
      checkLines[1] = newLine;
      PolylinePtr tmp = Polyline::make(checkLines);
      if (tmp->lines.size() == 3) checkOk = checkTraceShape(tmp->offsetShape(currentHalfWidth, 0));
      deltaDist /= 2;
      if (checkOk) {
        result = checkLines[1];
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
  if (result && board.changedArea) {
    joinChangedArea(checkLines[0]->intersectionApprox(*result));
    joinChangedArea(checkLines[2]->intersectionApprox(*result));
    joinChangedArea(currentCorner);
  }
  return result;
}

namespace {

/// The data Java collects in the contact loop of smoothenStart/EndCornerAtTrace.
struct OtherTraceInfo {
  bool acuteAngle = false;
  bool bend = false;
  FloatPoint otherTraceCornerApprox;
  LinePtr otherTraceLine;
  LinePtr otherPrevTraceLine;
  Side prevCornerSide = Side::COLLINEAR;
};

/// Returns false where Java returns null from inside the loop.
bool collectOtherTrace45(PolylineTrace& trace, bool atStart, const PointPtr& currentEndCorner,
                         const PointPtr& currentPrevEndCorner, const Direction& lineDirection,
                         const Direction& prevLineDirection, const Polyline& tracePolyline,
                         OtherTraceInfo& info) {
  model::items::ItemSet contactList = atStart ? trace.getStartContacts() : trace.getEndContacts();
  for (Item* currentContact : contactList) {
    auto* contactTrace = dynamic_cast<PolylineTrace*>(currentContact);
    if (contactTrace == nullptr || currentContact->isShoveFixed()) return false;
    const Polyline& contactTracePolyline = *contactTrace->polyline();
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
      if (currentOtherTraceLine->direction()->isOrthogonal()) {
        info.acuteAngle = true;
        otherTraceFound = true;
      }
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

PolylinePtr TraceTightener45::smoothenStartCornerAtTrace(PolylineTrace& trace) {
  PolylinePtr tracePolyline = trace.polyline();
  PointPtr currentEndCorner = tracePolyline->corner(0);
  if (currentClipShape && currentClipShape->isOutside(*currentEndCorner)) return nullptr;
  PointPtr currentPrevEndCorner = tracePolyline->corner(1);
  DirectionPtr lineDirection = tracePolyline->lines.at(1)->direction();
  DirectionPtr prevLineDirection = tracePolyline->lines.at(2)->direction();
  OtherTraceInfo info;
  if (!collectOtherTrace45(trace, true, currentEndCorner, currentPrevEndCorner, *lineDirection,
                           *prevLineDirection, *tracePolyline, info)) {
    return nullptr;
  }
  const std::vector<LinePtr>& traceLines = tracePolyline->lines;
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
      std::vector<LinePtr> newLines;
      newLines.reserve(traceLines.size() + 1);
      newLines.push_back(info.otherTraceLine);
      newLines.push_back(addLine);
      newLines.insert(newLines.end(), traceLines.begin() + 1, traceLines.end());
      return Polyline::make(newLines);
    }
  } else if (info.bend) {
    std::vector<LinePtr> checkLineArr;
    checkLineArr.reserve(traceLines.size() + 1);
    checkLineArr.push_back(info.otherPrevTraceLine);
    checkLineArr.push_back(info.otherTraceLine);
    checkLineArr.insert(checkLineArr.end(), traceLines.begin() + 1, traceLines.end());
    LinePtr newLine = repositionLine(checkLineArr, 2);
    if (newLine) {
      std::vector<LinePtr> newLines;
      newLines.reserve(traceLines.size());
      newLines.push_back(info.otherTraceLine);
      newLines.push_back(newLine);
      newLines.insert(newLines.end(), traceLines.begin() + 2, traceLines.end());
      return Polyline::make(newLines);
    }
  }
  return nullptr;
}

PolylinePtr TraceTightener45::smoothenEndCornerAtTrace(PolylineTrace& trace) {
  PolylinePtr tracePolyline = trace.polyline();
  PointPtr currentEndCorner = tracePolyline->lastCorner();
  if (currentClipShape && currentClipShape->isOutside(*currentEndCorner)) return nullptr;
  PointPtr currentPrevEndCorner = tracePolyline->corner(tracePolyline->cornerCount() - 2);
  const std::vector<LinePtr>& traceLines = tracePolyline->lines;
  const int lineCount = static_cast<int>(traceLines.size());
  DirectionPtr lineDirection = traceLines.at(static_cast<size_t>(lineCount - 2))->direction()->opposite();
  DirectionPtr prevLineDirection =
      traceLines.at(static_cast<size_t>(lineCount - 3))->direction()->opposite();
  OtherTraceInfo info;
  if (!collectOtherTrace45(trace, false, currentEndCorner, currentPrevEndCorner, *lineDirection,
                           *prevLineDirection, *tracePolyline, info)) {
    return nullptr;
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
      std::vector<LinePtr> newLines(traceLines.begin(), traceLines.end() - 1);
      newLines.push_back(addLine);
      newLines.push_back(info.otherTraceLine);
      return Polyline::make(newLines);
    }
  } else if (info.bend) {
    std::vector<LinePtr> checkLineArr(traceLines.begin(), traceLines.end() - 1);
    checkLineArr.push_back(info.otherTraceLine);
    checkLineArr.push_back(info.otherPrevTraceLine);
    LinePtr newLine = repositionLine(checkLineArr, lineCount - 2);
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
