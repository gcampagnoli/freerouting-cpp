// Port of app.freerouting.datastructures.PlanarDelaunayTriangulation
#include "freerouting/datastructures/PlanarDelaunayTriangulation.hpp"

#include "freerouting/geometry/planar/FloatPoint.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/Limits.hpp"
#include "freerouting/geometry/planar/Point.hpp"
#include "freerouting/geometry/planar/Side.hpp"
#include "freerouting/java_compat.hpp"
#include "freerouting/logger/FRLogger.hpp"

#include <algorithm>
#include <array>
#include <deque>
#include <optional>
#include <stdexcept>

namespace freerouting::datastructures {

using geometry::planar::IntPoint;
using geometry::planar::Limits;
using geometry::planar::PointPtr;
using geometry::planar::Side;
using logger::FRLogger;

namespace {

constexpr int kSeed = 99;

struct Triangle;

struct Corner {
  const PlanarDelaunayTriangulation::Storable* object;
  PointPtr coor;
  Side sideOf(const Corner& p1, const Corner& p2) const {
    return coor->sideOf(*p1.coor, *p2.coor);
  }
};

struct Edge {
  Corner* startCorner;
  Corner* endCorner;
  int id;
  Triangle* leftTriangle = nullptr;
  Triangle* rightTriangle = nullptr;

  /// Common corner of this and other (identity comparison as in Java); nullptr if none.
  Corner* commonCorner(const Edge& other) const {
    if (other.startCorner == this->startCorner || other.endCorner == this->startCorner) {
      return this->startCorner;
    }
    if (other.startCorner == this->endCorner || other.endCorner == this->endCorner) {
      return this->endCorner;
    }
    return nullptr;
  }

  Triangle* otherNeighbour(const Triangle* triangle) const {
    if (triangle == this->leftTriangle) return this->rightTriangle;
    if (triangle == this->rightTriangle) return this->leftTriangle;
    FRLogger::warn("Edge.other_neighbour: inconsistent neighbour triangle");
    return nullptr;
  }

  bool isLegal() const;
  bool validate() const;
};

struct Triangle {
  std::array<Edge*, 3> edgeLines;
  Triangle* firstParent;
  std::vector<Triangle*> children;
  std::optional<std::array<bool, 3>> isOnTheLeftOfEdgeLine;

  Triangle(std::array<Edge*, 3> edgeLines, Triangle* firstParent)
      : edgeLines(edgeLines), firstParent(firstParent) {}

  bool isLeaf() const { return children.empty(); }

  Corner* getCorner(int no) const {
    if (no < 0 || no >= 3) {
      FRLogger::warn("Triangle.get_corner: no out of range");
      return nullptr;
    }
    const Edge* currentEdge = edgeLines[static_cast<size_t>(no)];
    if (currentEdge->leftTriangle == this) return currentEdge->startCorner;
    if (currentEdge->rightTriangle == this) return currentEdge->endCorner;
    FRLogger::warn("Triangle.get_corner: inconsistent edge lines");
    return nullptr;
  }

  Corner* oppositeCorner(const Edge* edgeLine) const {
    int edgeLineNo = -1;
    for (int i = 0; i < 3; i++) {
      if (this->edgeLines[static_cast<size_t>(i)] == edgeLine) {
        edgeLineNo = i;
        break;
      }
    }
    if (edgeLineNo < 0) {
      FRLogger::warn("Triangle.opposite_corner: edgeLine not found");
      return nullptr;
    }
    const Edge* nextEdge = this->edgeLines[static_cast<size_t>((edgeLineNo + 1) % 3)];
    return (nextEdge->leftTriangle == this) ? nextEdge->endCorner : nextEdge->startCorner;
  }

  bool contains(const Corner& corner) const {
    if (!isOnTheLeftOfEdgeLine) {
      FRLogger::warn("Triangle.contains: array isOnTheLeftOfEdgeLine not initialized");
      return false;
    }
    for (size_t i = 0; i < 3; i++) {
      const Edge* currentEdge = this->edgeLines[i];
      Side currentSide = corner.sideOf(*currentEdge->startCorner, *currentEdge->endCorner);
      if ((*isOnTheLeftOfEdgeLine)[i]) {
        if (currentSide == Side::ON_THE_RIGHT) return false;
      } else if (currentSide == Side::ON_THE_LEFT) {
        return false;
      }
    }
    return true;
  }

  void getLeafEdges(std::vector<Edge*>& resultEdges) const {
    if (this->isLeaf()) {
      for (Edge* currentEdge : this->edgeLines) {
        if (currentEdge->startCorner->object != nullptr && currentEdge->endCorner->object != nullptr) {
          resultEdges.push_back(currentEdge);
        }
      }
    } else {
      for (const Triangle* currentChild : this->children) {
        if (currentChild->firstParent == this) currentChild->getLeafEdges(resultEdges);
      }
    }
  }

  bool validate() const {
    bool result = true;
    if (this->isLeaf()) {
      const Edge* prevEdge = this->edgeLines[2];
      for (const Edge* currentEdge : this->edgeLines) {
        if (!currentEdge->validate()) result = false;
        const Corner* prevEndCorner =
            (prevEdge->leftTriangle == this) ? prevEdge->endCorner : prevEdge->startCorner;
        const Corner* currentStartCorner;
        if (currentEdge->leftTriangle == this) {
          currentStartCorner = currentEdge->startCorner;
        } else if (currentEdge->rightTriangle == this) {
          currentStartCorner = currentEdge->endCorner;
        } else {
          FRLogger::warn("Triangle.validate: edge inconsistent");
          return false;
        }
        if (currentStartCorner != prevEndCorner) {
          FRLogger::warn("Triangle.validate: corner inconsistent");
          result = false;
        }
        prevEdge = currentEdge;
      }
    } else {
      for (const Triangle* currentChild : this->children) {
        if (currentChild->firstParent == this) currentChild->validate();
      }
    }
    return result;
  }

  void initializeIsOnTheLeftOfEdgeLineArray() {
    if (isOnTheLeftOfEdgeLine) return;
    std::array<bool, 3> arr{};
    for (size_t i = 0; i < 3; i++) arr[i] = this->edgeLines[i]->leftTriangle == this;
    isOnTheLeftOfEdgeLine = arr;
  }
};

bool Edge::isLegal() const {
  if (this->leftTriangle == nullptr || this->rightTriangle == nullptr) return true;
  const Corner* leftOppositeCorner = this->leftTriangle->oppositeCorner(this);
  const Corner* rightOppositeCorner = this->rightTriangle->oppositeCorner(this);
  bool insideCircle = rightOppositeCorner->coor->toFloat().insideCircle(
      this->startCorner->coor->toFloat(), leftOppositeCorner->coor->toFloat(),
      this->endCorner->coor->toFloat());
  return !insideCircle;
}

bool Edge::validate() const {
  bool result = true;
  auto check = [this, &result](const Triangle* t, const char* nullMsg, const char* missingMsg) {
    if (t == nullptr) {
      if (this->startCorner->object != nullptr || this->endCorner->object != nullptr) {
        FRLogger::warn(nullMsg);
        result = false;
      }
    } else if (std::find(t->edgeLines.begin(), t->edgeLines.end(), this) == t->edgeLines.end()) {
      FRLogger::warn(missingMsg);
      result = false;
    }
  };
  check(leftTriangle, "Edge.validate: left triangle may be null only for bounding edges",
        "Edge.validate: left triangle does not contain this edge");
  check(rightTriangle, "Edge.validate: right triangle may be null only for bounding edges",
        "Edge.validate: right triangle does not contain this edge");
  return result;
}

}  // namespace

struct PlanarDelaunayTriangulation::Impl {
  std::deque<Corner> corners;
  std::vector<std::unique_ptr<Edge>> edges;
  std::vector<std::unique_ptr<Triangle>> triangles;
  int lastEdgeId = 0;
  Triangle* anchor = nullptr;  // TriangleGraph
  std::vector<Edge*> degenerateEdges;

  Corner* newCorner(const Storable* object, PointPtr coor) {
    corners.push_back(Corner{object, std::move(coor)});
    return &corners.back();
  }

  Edge* newEdge(Corner* startCorner, Corner* endCorner) {
    edges.push_back(std::make_unique<Edge>(Edge{startCorner, endCorner, ++lastEdgeId}));
    return edges.back().get();
  }

  Triangle* newTriangle(std::array<Edge*, 3> edgeLines, Triangle* firstParent) {
    triangles.push_back(std::make_unique<Triangle>(edgeLines, firstParent));
    return triangles.back().get();
  }

  // ---- TriangleGraph ----

  void graphInsert(Triangle* triangle, Triangle* parent) {
    triangle->initializeIsOnTheLeftOfEdgeLineArray();
    if (parent == nullptr) {
      anchor = triangle;
    } else {
      parent->children.push_back(triangle);
    }
  }

  Triangle* positionLocate(const Corner& corner) {
    if (anchor == nullptr) return nullptr;
    if (anchor->children.empty()) return anchor;
    for (Triangle* currentChild : anchor->children) {
      Triangle* result = positionLocateReku(corner, currentChild);
      if (result != nullptr) return result;
    }
    FRLogger::warn("TriangleGraph.position_locate: containing triangle not found");
    return nullptr;
  }

  Triangle* positionLocateReku(const Corner& corner, Triangle* triangle) {
    if (!triangle->contains(corner)) return nullptr;
    if (triangle->isLeaf()) return triangle;
    for (Triangle* currentChild : triangle->children) {
      Triangle* result = positionLocateReku(corner, currentChild);
      if (result != nullptr) return result;
    }
    FRLogger::warn("TriangleGraph.position_locate_reku: containing triangle not found");
    return nullptr;
  }

  // ---- Edge.flip ----

  Edge* flip(Edge* e) {
    Edge* flippedEdge =
        newEdge(e->rightTriangle->oppositeCorner(e), e->leftTriangle->oppositeCorner(e));
    Triangle* const firstParent = e->leftTriangle;
    int leftIndex = -1;
    int rightIndex = -1;
    for (int i = 0; i < 3; i++) {
      if (e->leftTriangle->edgeLines[static_cast<size_t>(i)] == e) leftIndex = i;
      if (e->rightTriangle->edgeLines[static_cast<size_t>(i)] == e) rightIndex = i;
    }
    if (leftIndex < 0 || rightIndex < 0) {
      FRLogger::warn("Edge.flip: edge line inconsistent");
      return nullptr;
    }
    Edge* const leftPrevEdge = e->leftTriangle->edgeLines[static_cast<size_t>((leftIndex + 2) % 3)];
    Edge* const leftNextEdge = e->leftTriangle->edgeLines[static_cast<size_t>((leftIndex + 1) % 3)];
    Edge* const rightPrevEdge = e->rightTriangle->edgeLines[static_cast<size_t>((rightIndex + 2) % 3)];
    Edge* const rightNextEdge = e->rightTriangle->edgeLines[static_cast<size_t>((rightIndex + 1) % 3)];

    Triangle* newLeftTriangle = newTriangle({flippedEdge, leftPrevEdge, rightNextEdge}, firstParent);
    flippedEdge->leftTriangle = newLeftTriangle;
    if (leftPrevEdge->leftTriangle == e->leftTriangle) {
      leftPrevEdge->leftTriangle = newLeftTriangle;
    } else {
      leftPrevEdge->rightTriangle = newLeftTriangle;
    }
    if (rightNextEdge->leftTriangle == e->rightTriangle) {
      rightNextEdge->leftTriangle = newLeftTriangle;
    } else {
      rightNextEdge->rightTriangle = newLeftTriangle;
    }

    Triangle* newRightTriangle =
        newTriangle({flippedEdge, rightPrevEdge, leftNextEdge}, firstParent);
    flippedEdge->rightTriangle = newRightTriangle;
    if (rightPrevEdge->leftTriangle == e->rightTriangle) {
      rightPrevEdge->leftTriangle = newRightTriangle;
    } else {
      rightPrevEdge->rightTriangle = newRightTriangle;
    }
    if (leftNextEdge->leftTriangle == e->leftTriangle) {
      leftNextEdge->leftTriangle = newRightTriangle;
    } else {
      leftNextEdge->rightTriangle = newRightTriangle;
    }
    return flippedEdge;
  }

  // ---- Triangle splits ----

  std::array<Triangle*, 3> splitAtInnerPoint(Triangle* t, Corner* corner) {
    // Java creates three edges here that are never used; they still consume edge ids, which
    // determine the order of the result edges, so they are created as well.
    for (int i = 0; i < 3; i++) newEdge(t->getCorner(i), corner);
    std::array<Triangle*, 3> newTriangles{};
    newTriangles[0] = newTriangle(
        {t->edgeLines[0], newEdge(t->getCorner(1), corner), newEdge(corner, t->getCorner(0))}, t);
    newTriangles[1] = newTriangle(
        {t->edgeLines[1], newEdge(t->getCorner(2), corner), newTriangles[0]->edgeLines[1]}, t);
    newTriangles[2] = newTriangle(
        {t->edgeLines[2], newTriangles[0]->edgeLines[2], newTriangles[1]->edgeLines[1]}, t);
    for (int i = 0; i < 3; i++) {
      Edge* currentEdge = newTriangles[static_cast<size_t>(i)]->edgeLines[0];
      if (currentEdge->leftTriangle == t) {
        currentEdge->leftTriangle = newTriangles[static_cast<size_t>(i)];
      } else {
        currentEdge->rightTriangle = newTriangles[static_cast<size_t>(i)];
      }
    }
    Edge* currentEdge = newTriangles[0]->edgeLines[1];
    currentEdge->leftTriangle = newTriangles[0];
    currentEdge->rightTriangle = newTriangles[1];
    currentEdge = newTriangles[1]->edgeLines[1];
    currentEdge->leftTriangle = newTriangles[1];
    currentEdge->rightTriangle = newTriangles[2];
    currentEdge = newTriangles[2]->edgeLines[1];
    currentEdge->leftTriangle = newTriangles[0];
    currentEdge->rightTriangle = newTriangles[2];
    return newTriangles;
  }

  std::optional<std::array<Triangle*, 4>> splitAtBorderPoint(Triangle* t, Corner* corner,
                                                            Triangle* neighbourToSplit) {
    int thisTouchingEdgeNo = -1;
    int neighbourTouchingEdgeNo = -1;
    Edge* touchingEdge = nullptr;
    Edge* otherTouchingEdge = nullptr;
    for (int i = 0; i < 3; i++) {
      Edge* currentEdge = t->edgeLines[static_cast<size_t>(i)];
      if (corner->sideOf(*currentEdge->startCorner, *currentEdge->endCorner) == Side::COLLINEAR) {
        thisTouchingEdgeNo = i;
        touchingEdge = currentEdge;
      }
      currentEdge = neighbourToSplit->edgeLines[static_cast<size_t>(i)];
      if (corner->sideOf(*currentEdge->startCorner, *currentEdge->endCorner) == Side::COLLINEAR) {
        neighbourTouchingEdgeNo = i;
        otherTouchingEdge = currentEdge;
      }
    }
    if (thisTouchingEdgeNo < 0 || neighbourTouchingEdgeNo < 0) {
      FRLogger::warn("Triangle.split_at_border_point: touching edge not found");
      return std::nullopt;
    }
    if (touchingEdge != otherTouchingEdge) {
      FRLogger::warn("Triangle.split_at_border_point: edges inconsistent");
      return std::nullopt;
    }
    std::array<Triangle*, 4> newTriangles{};
    Edge* firstCommonNewEdge;
    Edge* secondCommonNewEdge;
    if (t == touchingEdge->leftTriangle) {
      firstCommonNewEdge = newEdge(touchingEdge->startCorner, corner);
      secondCommonNewEdge = newEdge(corner, touchingEdge->endCorner);
    } else {
      firstCommonNewEdge = newEdge(touchingEdge->endCorner, corner);
      secondCommonNewEdge = newEdge(corner, touchingEdge->startCorner);
    }
    Edge* prevEdge = t->edgeLines[static_cast<size_t>((thisTouchingEdgeNo + 2) % 3)];
    Edge* thisSplittingEdge = (t == prevEdge->leftTriangle)
                                  ? newEdge(corner, prevEdge->startCorner)
                                  : newEdge(corner, prevEdge->endCorner);
    newTriangles[0] = newTriangle({prevEdge, firstCommonNewEdge, thisSplittingEdge}, t);
    if (t == prevEdge->leftTriangle) {
      prevEdge->leftTriangle = newTriangles[0];
    } else {
      prevEdge->rightTriangle = newTriangles[0];
    }
    firstCommonNewEdge->leftTriangle = newTriangles[0];
    thisSplittingEdge->leftTriangle = newTriangles[0];

    Edge* const nextEdge = t->edgeLines[static_cast<size_t>((thisTouchingEdgeNo + 1) % 3)];
    newTriangles[1] = newTriangle({thisSplittingEdge, secondCommonNewEdge, nextEdge}, t);
    thisSplittingEdge->rightTriangle = newTriangles[1];
    secondCommonNewEdge->leftTriangle = newTriangles[1];
    if (t == nextEdge->leftTriangle) {
      nextEdge->leftTriangle = newTriangles[1];
    } else {
      nextEdge->rightTriangle = newTriangles[1];
    }

    Edge* neighbourNextEdge =
        neighbourToSplit->edgeLines[static_cast<size_t>((neighbourTouchingEdgeNo + 1) % 3)];
    Edge* neighbourSplittingEdge = (neighbourToSplit == neighbourNextEdge->leftTriangle)
                                       ? newEdge(neighbourNextEdge->endCorner, corner)
                                       : newEdge(neighbourNextEdge->startCorner, corner);
    newTriangles[2] = newTriangle({neighbourSplittingEdge, firstCommonNewEdge, neighbourNextEdge},
                                  neighbourToSplit);
    neighbourSplittingEdge->leftTriangle = newTriangles[2];
    firstCommonNewEdge->rightTriangle = newTriangles[2];
    if (neighbourToSplit == neighbourNextEdge->leftTriangle) {
      neighbourNextEdge->leftTriangle = newTriangles[2];
    } else {
      neighbourNextEdge->rightTriangle = newTriangles[2];
    }

    prevEdge = neighbourToSplit->edgeLines[static_cast<size_t>((neighbourTouchingEdgeNo + 2) % 3)];
    newTriangles[3] = newTriangle({prevEdge, secondCommonNewEdge, neighbourSplittingEdge},
                                  neighbourToSplit);
    if (neighbourToSplit == prevEdge->leftTriangle) {
      prevEdge->leftTriangle = newTriangles[3];
    } else {
      prevEdge->rightTriangle = newTriangles[3];
    }
    secondCommonNewEdge->rightTriangle = newTriangles[3];
    neighbourSplittingEdge->rightTriangle = newTriangles[3];
    return newTriangles;
  }

  // ---- triangulation ----

  bool split(Triangle* triangle, Corner* corner) {
    Edge* containingEdge = nullptr;
    for (Edge* currentEdge : triangle->edgeLines) {
      Side currentSide =
          (currentEdge->leftTriangle == triangle)
              ? corner->sideOf(*currentEdge->startCorner, *currentEdge->endCorner)
              : corner->sideOf(*currentEdge->endCorner, *currentEdge->startCorner);
      if (currentSide == Side::ON_THE_RIGHT) {
        FRLogger::warn("PlanarDelaunayTriangulation.split: corner is outside");
        return false;
      }
      if (currentSide == Side::COLLINEAR) {
        if (containingEdge != nullptr) {
          Corner* commonCorner = currentEdge->commonCorner(*containingEdge);
          if (commonCorner == nullptr) {
            FRLogger::warn("PlanarDelaunayTriangulation.split: common corner expected");
            return false;
          }
          if (corner->object == commonCorner->object) return false;
          degenerateEdges.push_back(newEdge(corner, commonCorner));
          return true;
        }
        containingEdge = currentEdge;
      }
    }
    if (containingEdge == nullptr) {
      std::array<Triangle*, 3> newTriangles = splitAtInnerPoint(triangle, corner);
      for (Triangle* currentTriangle : newTriangles) graphInsert(currentTriangle, triangle);
      for (Edge* e : triangle->edgeLines) legalizeEdge(corner, e);
    } else {
      Triangle* neighbourToSplit = containingEdge->otherNeighbour(triangle);
      auto newTriangles = splitAtBorderPoint(triangle, corner, neighbourToSplit);
      if (!newTriangles) return false;
      graphInsert((*newTriangles)[0], triangle);
      graphInsert((*newTriangles)[1], triangle);
      graphInsert((*newTriangles)[2], neighbourToSplit);
      graphInsert((*newTriangles)[3], neighbourToSplit);
      for (Edge* currentEdge : triangle->edgeLines) {
        if (currentEdge != containingEdge) legalizeEdge(corner, currentEdge);
      }
      for (Edge* currentEdge : neighbourToSplit->edgeLines) {
        if (currentEdge != containingEdge) legalizeEdge(corner, currentEdge);
      }
    }
    return true;
  }

  bool legalizeEdge(Corner* corner, Edge* edge) {
    if (edge->isLegal()) return false;
    Triangle* triangleToChange;
    if (edge->leftTriangle->oppositeCorner(edge) == corner) {
      triangleToChange = edge->rightTriangle;
    } else if (edge->rightTriangle->oppositeCorner(edge) == corner) {
      triangleToChange = edge->leftTriangle;
    } else {
      FRLogger::warn("PlanarDelaunayTriangulation.legalize_edge: edge lines inconsistent");
      return false;
    }
    Edge* flippedEdge = flip(edge);
    if (flippedEdge == nullptr) {
      // Java dereferences the null result (NullPointerException).
      throw std::logic_error("PlanarDelaunayTriangulation.legalizeEdge: flip failed");
    }
    graphInsert(flippedEdge->leftTriangle, edge->leftTriangle);
    graphInsert(flippedEdge->rightTriangle, edge->leftTriangle);
    graphInsert(flippedEdge->leftTriangle, edge->rightTriangle);
    graphInsert(flippedEdge->rightTriangle, edge->rightTriangle);
    for (Edge* currentEdge : triangleToChange->edgeLines) {
      if (currentEdge != edge) legalizeEdge(corner, currentEdge);
    }
    return true;
  }
};

PlanarDelaunayTriangulation::PlanarDelaunayTriangulation(
    const std::vector<const Storable*>& objectList)
    : impl_(std::make_unique<Impl>()) {
  Impl& d = *impl_;
  std::vector<Corner*> cornerList;
  for (const Storable* currentObject : objectList) {
    for (const PointPtr& currentCorner : currentObject->getTriangulationCorners()) {
      cornerList.push_back(d.newCorner(currentObject, currentCorner));
    }
  }
  // Java Collections.shuffle(list, new Random(seed)).
  JavaRandom rnd(kSeed);
  for (int i = static_cast<int>(cornerList.size()); i > 1; i--) {
    std::swap(cornerList[static_cast<size_t>(i - 1)], cornerList[static_cast<size_t>(rnd.nextInt(i))]);
  }
  const int boundingCoor = Limits::CRIT_INT;
  std::array<Corner*, 3> boundingCorners = {
      d.newCorner(nullptr, IntPoint::make(boundingCoor, 0)),
      d.newCorner(nullptr, IntPoint::make(0, boundingCoor)),
      d.newCorner(nullptr, IntPoint::make(-boundingCoor, -boundingCoor))};
  std::array<Edge*, 3> edgeLines{};
  for (size_t i = 0; i < 2; i++) edgeLines[i] = d.newEdge(boundingCorners[i], boundingCorners[i + 1]);
  edgeLines[2] = d.newEdge(boundingCorners[2], boundingCorners[0]);
  Triangle* startTriangle = d.newTriangle(edgeLines, nullptr);
  for (Edge* currentEdge : edgeLines) currentEdge->leftTriangle = startTriangle;
  d.graphInsert(startTriangle, nullptr);
  for (Corner* currentCorner : cornerList) {
    Triangle* triangleToSplit = d.positionLocate(*currentCorner);
    if (triangleToSplit == nullptr) {
      // Java passes null on to split() and fails with a NullPointerException.
      throw std::logic_error("PlanarDelaunayTriangulation: containing triangle not found");
    }
    d.split(triangleToSplit, currentCorner);
  }
}

PlanarDelaunayTriangulation::~PlanarDelaunayTriangulation() = default;

std::vector<PlanarDelaunayTriangulation::ResultEdge> PlanarDelaunayTriangulation::getEdgeLines()
    const {
  std::vector<ResultEdge> result;
  for (const Edge* currentEdge : impl_->degenerateEdges) {
    result.push_back({currentEdge->startCorner->coor, currentEdge->startCorner->object,
                      currentEdge->endCorner->coor, currentEdge->endCorner->object});
  }
  if (impl_->anchor != nullptr) {
    // Java TreeSet<Edge> ordered by edge id.
    std::vector<Edge*> resultEdges;
    impl_->anchor->getLeafEdges(resultEdges);
    std::sort(resultEdges.begin(), resultEdges.end(),
              [](const Edge* a, const Edge* b) { return a->id < b->id; });
    resultEdges.erase(std::unique(resultEdges.begin(), resultEdges.end()), resultEdges.end());
    for (const Edge* currentEdge : resultEdges) {
      result.push_back({currentEdge->startCorner->coor, currentEdge->startCorner->object,
                        currentEdge->endCorner->coor, currentEdge->endCorner->object});
    }
  }
  return result;
}

bool PlanarDelaunayTriangulation::validate() const {
  bool result = impl_->anchor->validate();
  if (result) {
    FRLogger::warn("Delaunay triangulation check passed ok");
  } else {
    FRLogger::warn("Delaunay triangulation check has detected problems");
  }
  return result;
}

}  // namespace freerouting::datastructures
