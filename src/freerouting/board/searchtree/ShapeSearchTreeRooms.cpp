// The autoroute room methods of app.freerouting.board.searchtree.ShapeSearchTree,
// ShapeSearchTree45Degree and ShapeSearchTree90Degree (completeShape, restrainShape,
// divideLargeRoom).
//
// The COMPLETE_SHAPE debug-anchor traces (hard coded net/coordinate filters) are not ported; they
// do not change the result.

#include "freerouting/FastCast.hpp"
#include "freerouting/autoroute/expansion/FreeSpaceExpansionRoom.hpp"
#include "freerouting/board/facade/BasicBoard.hpp"
#include "freerouting/board/model/items/Item.hpp"
#include "freerouting/board/searchtree/ShapeSearchTree.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/IntOctagon.hpp"
#include "freerouting/geometry/planar/Line.hpp"
#include "freerouting/geometry/planar/LineSegment.hpp"
#include "freerouting/geometry/planar/RegularTileShape.hpp"
#include "freerouting/geometry/planar/Side.hpp"
#include "freerouting/geometry/planar/Simplex.hpp"
#include "freerouting/geometry/planar/TileShape.hpp"
#include "freerouting/logger/FRLogger.hpp"

#include <algorithm>
#include <sstream>

namespace freerouting::board::searchtree {

namespace planar = geometry::planar;
using autoroute::expansion::CompleteFreeSpaceExpansionRoom;
using autoroute::expansion::IncompleteFreeSpaceExpansionRoom;
using datastructures::ReentrantReadWriteLock;
using logger = freerouting::logger::FRLogger;
using Leaf = datastructures::ShapeTree::Leaf;
using TreeNode = datastructures::ShapeTree::TreeNode;
using InnerNode = datastructures::ShapeTree::InnerNode;

namespace {

ShapeSearchTree::IncompleteRoomPtr newRoom(planar::TileShapePtr shape, int layer,
                                           planar::TileShapePtr containedShape) {
  return std::make_shared<IncompleteFreeSpaceExpansionRoom>(std::move(shape), layer,
                                                            std::move(containedShape));
}

std::string describeBounds(const planar::IntBox& bounds) {
  std::ostringstream out;
  out << "[(" << bounds.ll->x << "," << bounds.ll->y << ")..(" << bounds.ur->x << ","
      << bounds.ur->y << ")]";
  return out.str();
}

int obstacleId(const SearchTreeObject* object) {
  auto* item = fastCast<const model::items::Item>(object);
  return item != nullptr ? item->getId() : -1;
}

void traceBlocked(int netNumber, int roomLayer, const planar::IntBox& contained,
                  const SearchTreeObject* currentObject, const planar::IntBox& obstacleBounds) {
  if (!logger::isTraceEnabled()) return;
  std::string type = fastCast<const CompleteFreeSpaceExpansionRoom>(currentObject) != nullptr
                         ? "CompleteFreeSpaceExpansionRoom"
                         : "Item";
  logger::trace("COMPLETE_SHAPE_BLOCKED net=" + std::to_string(netNumber) +
                ", layer=" + std::to_string(roomLayer) + ", contained=" + describeBounds(contained) +
                ", obstacle_type=" + type + ", obstacle_id=" + std::to_string(obstacleId(currentObject)) +
                ", obstacle_bounds=" + describeBounds(obstacleBounds));
}

/// Java ArrayStack traversal: pop() of an empty stack or a null child ends the loop.
TreeNode* popNode(std::vector<TreeNode*>& stack) {
  if (stack.empty()) return nullptr;
  TreeNode* node = stack.back();
  stack.pop_back();
  return node;
}

}  // namespace

// ------------------------------------------------------------------------------------------
// ShapeSearchTree
// ------------------------------------------------------------------------------------------

ShapeSearchTree::IncompleteRooms ShapeSearchTree::completeShape(
    const IncompleteFreeSpaceExpansionRoom& room, int netNumber, const SearchTreeObject* ignoreObject,
    const planar::TileShapePtr& ignoreShape) {
  ReentrantReadWriteLock::ReadGuard lock(treeLock());
  if (room.getContainedShape() == nullptr) {
    logger::warn("ShapeSearchTree.completeShape: shapeToBeContained != null expected");
    return {};
  }
  if (this->root == nullptr) {
    return {};
  }
  planar::TileShapePtr startShape = board->getBoundingBox();
  if (room.getShape() != nullptr) {
    startShape = startShape->intersection(*room.getShape());
  }
  planar::RegularTileShapePtr boundingShape = startShape->boundingShape(this->boundingDirections_);
  IncompleteRooms result;
  if (startShape->dimension() == 2) {
    result.push_back(newRoom(startShape, room.getLayer(), room.getContainedShape()));
  }
  std::vector<Leaf*> overlappingLeaves;
  int roomLayer = room.getLayer();
  {
    std::vector<TreeNode*> stack;
    stack.push_back(this->root.get());
    TreeNode* currentNode;
    while ((currentNode = popNode(stack)) != nullptr) {
      if (currentNode->boundingShape->intersects(static_cast<const planar::Shape&>(*boundingShape))) {
        if (auto* leaf = currentNode->isLeaf ? static_cast<Leaf*>(currentNode) : nullptr) {
          overlappingLeaves.push_back(leaf);
        } else {
          auto* inner = static_cast<InnerNode*>(currentNode);
          stack.push_back(inner->firstChild.get());
          stack.push_back(inner->secondChild.get());
        }
      }
    }
  }
  std::stable_sort(overlappingLeaves.begin(), overlappingLeaves.end(),
                   [](const Leaf* a, const Leaf* b) { return a->compareTo(*b) < 0; });
  for (Leaf* currentLeaf : overlappingLeaves) {
    auto* currentObject = fastCast<SearchTreeObject>(currentLeaf->object);
    int shapeIndex = currentLeaf->shapeIndexInObject;
    if (currentObject->isTraceObstacle(netNumber, shapeIndex) &&
        currentObject->shapeLayer(shapeIndex) == roomLayer && currentObject != ignoreObject) {
      planar::TileShapePtr currentObjectShape = currentObject->getTreeShape(*this, shapeIndex);
      IncompleteRooms newResult;
      planar::RegularTileShapePtr newBoundingShape = planar::IntOctagon::EMPTY();
      for (const IncompleteRoomPtr& currentIncompleteRoom : result) {
        bool somethingChanged = false;
        planar::TileShapePtr intersection =
            currentIncompleteRoom->getShape()->intersection(*currentObjectShape);
        if (intersection->dimension() == 2) {
          bool ignoreExpansionRoom =
              fastCast<CompleteFreeSpaceExpansionRoom>(currentObject) != nullptr &&
              ignoreShape != nullptr && ignoreShape->contains(*intersection);
          if (!ignoreExpansionRoom) {
            somethingChanged = true;
            IncompleteRooms newRooms = restrainShape(*currentIncompleteRoom, *currentObjectShape);
            newResult.insert(newResult.end(), newRooms.begin(), newRooms.end());
            for (const IncompleteRoomPtr& tmpRoom : newResult) {
              newBoundingShape = newBoundingShape->unionWith(
                  *tmpRoom->getShape()->boundingShape(this->boundingDirections_));
            }
          }
        }
        if (!somethingChanged) {
          newResult.push_back(currentIncompleteRoom);
          newBoundingShape = newBoundingShape->unionWith(
              *currentIncompleteRoom->getShape()->boundingShape(this->boundingDirections_));
        }
      }
      result = std::move(newResult);
      boundingShape = newBoundingShape;
    }
  }
  return divideLargeRoom(std::move(result), *board->getBoundingBox());
}

ShapeSearchTree::IncompleteRooms ShapeSearchTree::restrainShape(
    const IncompleteFreeSpaceExpansionRoom& incompleteRoom, const planar::TileShape& obstacleShape) {
  IncompleteRooms result;
  planar::SimplexPtr obstacleSimplex = obstacleShape.toSimplex();
  planar::TileShapePtr shapeToBeContained = incompleteRoom.getContainedShape();
  if (shapeToBeContained != nullptr) {
    shapeToBeContained = shapeToBeContained->toSimplex();
  }
  planar::TileShapePtr roomShape = incompleteRoom.getShape();
  if (shapeToBeContained == nullptr || shapeToBeContained->isEmpty()) {
    logger::trace("ShapeSearchTree.restrain_shape: shapeToBeContained is empty");
    return result;
  }
  int layer = incompleteRoom.getLayer();
  planar::LinePtr cutLine;
  double cutLineDistance = -1;
  for (int i = 0; i < obstacleSimplex->borderLineCount(); i++) {
    planar::LineSegment currentLineSegment(*obstacleSimplex, i);
    if (roomShape->isIntersectedInteriorBy(currentLineSegment)) {
      planar::LinePtr currentLine = obstacleSimplex->borderLine(i);
      double currentMinDistance = shapeToBeContained->distanceToTheLeft(*currentLine);
      if (currentMinDistance > cutLineDistance) {
        cutLineDistance = currentMinDistance;
        cutLine = currentLine->opposite();
      }
    }
  }
  if (cutLine != nullptr) {
    planar::TileShapePtr resultPiece = planar::TileShape::getInstance(cutLine);
    if (roomShape != nullptr) {
      resultPiece = roomShape->intersection(*resultPiece);
    }
    if (resultPiece->dimension() >= 2) {
      result.push_back(newRoom(resultPiece, layer, shapeToBeContained));
    }
  } else {
    if (shapeToBeContained->dimension() < 1) {
      return result;
    }
    for (int i = 0; i < obstacleSimplex->borderLineCount(); i++) {
      planar::LineSegment currentLineSegment(*obstacleSimplex, i);
      if (roomShape->isIntersectedInteriorBy(currentLineSegment)) {
        planar::LinePtr currentLine = obstacleSimplex->borderLine(i);
        if (shapeToBeContained->sideOf(*currentLine) == planar::Side::COLLINEAR) {
          cutLine = currentLine->opposite();
          break;
        }
      }
    }
    if (cutLine == nullptr) {
      return result;
    }
    planar::TileShapePtr cutHalfPlane = planar::TileShape::getInstance(cutLine);
    planar::TileShapePtr newShapeToBeContained = shapeToBeContained->intersection(*cutHalfPlane);
    planar::TileShapePtr resultPiece =
        roomShape == nullptr ? cutHalfPlane : roomShape->intersection(*cutHalfPlane);
    if (resultPiece->dimension() >= 2) {
      result.push_back(newRoom(resultPiece, layer, newShapeToBeContained));
    }
    planar::TileShapePtr oppositeHalfPlane = planar::TileShape::getInstance(cutLine->opposite());
    planar::TileShapePtr restPiece =
        roomShape == nullptr ? oppositeHalfPlane : roomShape->intersection(*oppositeHalfPlane);
    if (restPiece->dimension() >= 2) {
      planar::TileShapePtr restShapeToBeContained = shapeToBeContained->intersection(*oppositeHalfPlane);
      auto restIncompleteRoom = newRoom(restPiece, layer, restShapeToBeContained);
      IncompleteRooms rest = restrainShape(*restIncompleteRoom, obstacleShape);
      result.insert(result.end(), rest.begin(), rest.end());
    }
  }
  return result;
}

ShapeSearchTree::IncompleteRooms ShapeSearchTree::divideLargeRoom(
    IncompleteRooms roomList, const planar::IntBox& boardBoundingBox) {
  if (roomList.size() != 1) {
    return roomList;
  }
  const IncompleteRoomPtr& currentRoom = roomList.front();
  planar::IntBoxPtr roomBoundingBox = currentRoom->getShape()->boundingBox();
  if (2 * roomBoundingBox->height() <= boardBoundingBox.height() ||
      2 * roomBoundingBox->width() <= boardBoundingBox.width()) {
    return roomList;
  }
  double maxSectionWidth = 0.5 * std::max(boardBoundingBox.height(), boardBoundingBox.width());
  std::vector<planar::TileShapePtr> sectionArr = currentRoom->getShape()->divideIntoSections(maxSectionWidth);
  IncompleteRooms result;
  for (const planar::TileShapePtr& currentSection : sectionArr) {
    planar::TileShapePtr currentShapeToBeContained =
        currentSection->intersection(*currentRoom->getContainedShape());
    result.push_back(newRoom(currentSection, currentRoom->getLayer(), currentShapeToBeContained));
  }
  return result;
}

// ------------------------------------------------------------------------------------------
// ShapeSearchTree45Degree
// ------------------------------------------------------------------------------------------

namespace {

bool obstacleSegmentTouchesInside(const planar::IntOctagon& obstacleShape, int obstacleBorderLineNo,
                                  const planar::IntOctagon& roomShape) {
  int currentBorderLineNo = obstacleBorderLineNo;
  int currentObstacleCornerX = obstacleShape.cornerX(obstacleBorderLineNo);
  int currentObstacleCornerY = obstacleShape.cornerY(obstacleBorderLineNo);
  for (int j = 0; j < 5; j++) {
    if (roomShape.sideOfBorderLine(currentObstacleCornerX, currentObstacleCornerY,
                                   currentBorderLineNo) != planar::Side::ON_THE_LEFT) {
      return false;
    }
    currentBorderLineNo = (currentBorderLineNo + 1) % 8;
  }
  int nextObstacleBorderLineNo = (obstacleBorderLineNo + 1) % 8;
  int nextObstacleCornerX = obstacleShape.cornerX(nextObstacleBorderLineNo);
  int nextObstacleCornerY = obstacleShape.cornerY(nextObstacleBorderLineNo);
  currentBorderLineNo = (obstacleBorderLineNo + 5) % 8;
  for (int j = 0; j < 3; j++) {
    if (roomShape.sideOfBorderLine(nextObstacleCornerX, nextObstacleCornerY, currentBorderLineNo) !=
        planar::Side::ON_THE_LEFT) {
      return false;
    }
    currentBorderLineNo = (currentBorderLineNo + 1) % 8;
  }
  return true;
}

double signedLineDistance(const planar::IntOctagon& obstacleShape, int obstacleLineNo,
                          const planar::IntOctagon& containedShape) {
  switch (obstacleLineNo) {
    case 0:
      return obstacleShape.bottomY - containedShape.topY;
    case 2:
      return containedShape.leftX - obstacleShape.rightX;
    case 4:
      return containedShape.bottomY - obstacleShape.topY;
    case 6:
      return obstacleShape.leftX - containedShape.rightX;
    case 1:
      return 0.5 * (containedShape.upperLeftDiagonalX - obstacleShape.lowerRightDiagonalX);
    case 3:
      return 0.5 * (containedShape.lowerLeftDiagonalX - obstacleShape.upperRightDiagonalX);
    case 5:
      return 0.5 * (obstacleShape.upperLeftDiagonalX - containedShape.lowerRightDiagonalX);
    case 7:
      return 0.5 * (obstacleShape.lowerLeftDiagonalX - containedShape.upperRightDiagonalX);
    default:
      logger::warn("ShapeSearchTree45Degree.signed_line_distance: obstacleLineNo out of range");
      return 0;
  }
}

}  // namespace

ShapeSearchTree::IncompleteRooms ShapeSearchTree45Degree::completeShape(
    const IncompleteFreeSpaceExpansionRoom& room, int netNumber, const SearchTreeObject* ignoreObject,
    const planar::TileShapePtr& ignoreShape) {
  ReentrantReadWriteLock::ReadGuard lock(treeLock());
  planar::TileShapePtr containedRaw = room.getContainedShape();
  if (containedRaw == nullptr) {
    logger::warn("ShapeSearchTree45Degree.complete_shape: unexpected shape_to_be_contained == null");
    return {};
  }
  if (!containedRaw->isIntOctagon()) {
    logger::debug(
        "ShapeSearchTree45Degree.complete_shape: shape_to_be_contained is not an IntOctagon,"
        " using its bounding octagon");
  }
  planar::IntOctagonPtr shapeToBeContained = containedRaw->boundingOctagon();
  if (shapeToBeContained == nullptr) {
    logger::debug("ShapeSearchTree45Degree.complete_shape: bounding octagon is null");
    return {};
  }
  if (this->root == nullptr) {
    return {};
  }
  planar::IntOctagonPtr startShape = board->getBoundingBox()->boundingOctagon();
  if (room.getShape() != nullptr) {
    if (!room.getShape()->isIntOctagon()) {
      logger::warn("ShapeSearchTree45Degree.complete_shape: unexpected room shape type");
      return {};
    }
    startShape = room.getShape()->boundingOctagon()->intersection(*startShape);
  }
  planar::IntOctagonPtr boundingShape = startShape;
  int roomLayer = room.getLayer();
  IncompleteRooms result;
  result.push_back(newRoom(startShape, roomLayer, shapeToBeContained));
  // Port only: IntOctagon bounds are intersected directly (same result as the virtual call).
  planar::OctagonBounds boundingBounds = boundingShape->bounds();
  const uint64_t roomLayerBit = layerBit(roomLayer);
  auto nodeIntersects = [&boundingShape, &boundingBounds](const TreeNode* node) {
    return node->boundingOctagon != nullptr ? node->octagonBounds.intersects(boundingBounds)
                                            : node->boundingShape->intersects(*boundingShape);
  };
  std::vector<TreeNode*> stack;
  stack.push_back(this->root.get());
  for (;;) {
    TreeNode* currentNode = popNode(stack);
    if (currentNode == nullptr) {
      break;
    }
    // Port only: subtrees without a leaf on the room layer are skipped (their leaves fail the
    // sameLayer test below, which has no side effects).
    if ((currentNode->layerMask & roomLayerBit) == 0) {
      continue;
    }
    if (!nodeIntersects(currentNode)) {
      continue;
    }
    if (currentNode->isLeaf) {
      auto* currentLeaf = static_cast<Leaf*>(currentNode);
      auto* currentObject = fastCast<SearchTreeObject>(currentLeaf->object);
      int shapeIndex = currentLeaf->shapeIndexInObject;
      bool isObstacle = currentObject->isTraceObstacle(netNumber, shapeIndex);
      bool sameLayer = currentObject->shapeLayer(shapeIndex) == roomLayer;
      bool ignoredObject = currentObject == ignoreObject;
      if (!(isObstacle && sameLayer && !ignoredObject)) {
        continue;
      }
      planar::TileShapePtr treeShape = currentObject->getTreeShape(*this, shapeIndex);
      // IntOctagon::boundingOctagon returns the octagon itself.
      planar::IntOctagonPtr currentObjectShape =
          fastCast<const planar::IntOctagon>(treeShape.get()) != nullptr
              ? std::static_pointer_cast<const planar::IntOctagon>(std::move(treeShape))
              : treeShape->boundingOctagon();
      bool overlapsAny = false;
      for (const IncompleteRoomPtr& roomPiece : result) {
        const auto& pieceShape = static_cast<const planar::IntOctagon&>(*roomPiece->shapeRef());
        if (pieceShape.overlaps(*currentObjectShape)) {
          overlapsAny = true;
          break;
        }
      }
      if (!overlapsAny) {
        continue;
      }
      IncompleteRooms newResult;
      planar::IntOctagonPtr newBoundingShape = planar::IntOctagon::EMPTY();
      bool hadRoomsBeforeObstacle = !result.empty();
      for (const IncompleteRoomPtr& currentRoom : result) {
        const auto& currentShape = static_cast<const planar::IntOctagon&>(*currentRoom->shapeRef());
        if (currentShape.overlaps(*currentObjectShape)) {
          if (fastCast<CompleteFreeSpaceExpansionRoom>(currentObject) != nullptr &&
              ignoreShape != nullptr) {
            planar::IntOctagonPtr intersection = currentShape.intersection(*currentObjectShape);
            if (ignoreShape->contains(*intersection)) {
              if (!ignoreShape->contains(currentShape)) {
                newResult.push_back(currentRoom);
                newBoundingShape = newBoundingShape->unionWith(currentShape);
              }
              continue;
            }
          }
          IncompleteRooms newRestrainedShapes = restrainShape(*currentRoom, *currentObjectShape);
          newResult.insert(newResult.end(), newRestrainedShapes.begin(), newRestrainedShapes.end());
          for (const IncompleteRoomPtr& tmpShape : newRestrainedShapes) {
            newBoundingShape = newBoundingShape->unionWith(
                *std::static_pointer_cast<const planar::IntOctagon>(tmpShape->getShape()));
          }
        } else {
          newResult.push_back(currentRoom);
          newBoundingShape = newBoundingShape->unionWith(currentShape);
        }
      }
      if (hadRoomsBeforeObstacle && newResult.empty()) {
        traceBlocked(netNumber, roomLayer, *shapeToBeContained->boundingBox(), currentObject,
                     *currentObjectShape->boundingBox());
      }
      result = std::move(newResult);
      if (result.empty()) {
        break;
      }
      boundingShape = newBoundingShape;
      boundingBounds = boundingShape->bounds();
    } else {
      auto* inner = static_cast<InnerNode*>(currentNode);
      TreeNode* first = inner->firstChild.get();
      TreeNode* second = inner->secondChild.get();
      // Port only: test the children on the bounds copied in the parent (same result as
      // nodeIntersects(child), without loading a child node that is not visited).
      if (first != nullptr && (inner->firstChildHasBounds
                                   ? inner->firstChildBounds.intersects(boundingBounds)
                                   : nodeIntersects(first))) {
        stack.push_back(first);
      }
      if (second != nullptr && (inner->secondChildHasBounds
                                    ? inner->secondChildBounds.intersects(boundingBounds)
                                    : nodeIntersects(second))) {
        stack.push_back(second);
      }
    }
  }
  result = divideLargeRoom(std::move(result), *board->getBoundingBox());
  result.erase(std::remove_if(result.begin(), result.end(),
                              [](const IncompleteRoomPtr& expansionRoom) {
                                return expansionRoom->getContainedShape()->contains(
                                    *expansionRoom->getShape());
                              }),
               result.end());
  return result;
}

ShapeSearchTree::IncompleteRooms ShapeSearchTree45Degree::divideLargeRoom(
    IncompleteRooms roomList, const planar::IntBox& boardBoundingBox) {
  IncompleteRooms result = ShapeSearchTree::divideLargeRoom(std::move(roomList), boardBoundingBox);
  for (const IncompleteRoomPtr& currentRoom : result) {
    currentRoom->setShape(currentRoom->getShape()->boundingOctagon());
    currentRoom->setContainedShape(currentRoom->getContainedShape()->boundingOctagon());
  }
  return result;
}

ShapeSearchTree::IncompleteRooms ShapeSearchTree45Degree::restrainShape(
    const IncompleteFreeSpaceExpansionRoom& incompleteRoom, const planar::IntOctagon& obstacleShape) {
  IncompleteRooms result;
  const planar::TileShapePtr& containedShape = incompleteRoom.getContainedShape();
  if (containedShape == nullptr || containedShape->isEmpty()) {
    logger::debug("ShapeSearchTree45Degree.restrain_shape: shapeToBeContained is empty");
    return result;
  }
  planar::IntOctagonPtr shapeToBeContained;
  if (containedShape->isIntOctagon() ||
      fastCast<const planar::Simplex>(containedShape.get()) != nullptr) {
    shapeToBeContained = containedShape->boundingOctagon();
    if (shapeToBeContained == nullptr) {
      logger::warn("restrain_shape: cannot convert Simplex to IntOctagon");
      return {};
    }
  } else {
    logger::warn("restrain_shape: incompatible shape type");
    return {};
  }
  // Port only: the room octagon is used by reference (no shared_ptr from boundingOctagon() of an
  // IntOctagon, which returns the octagon itself); roomShapeHolder keeps a Simplex's octagon.
  planar::IntOctagonPtr roomShapeHolder;
  const planar::IntOctagon* roomShape = nullptr;
  const planar::TileShapePtr& rawRoomShape = incompleteRoom.shapeRef();
  if (rawRoomShape != nullptr && (rawRoomShape->isIntOctagon() ||
                                  fastCast<const planar::Simplex>(rawRoomShape.get()) != nullptr)) {
    roomShape = fastCast<const planar::IntOctagon>(rawRoomShape.get());
    if (roomShape == nullptr) {
      roomShapeHolder = rawRoomShape->boundingOctagon();
      roomShape = roomShapeHolder.get();
    }
    if (roomShape == nullptr) {
      logger::warn("restrain_shape: cannot convert room shape Simplex to IntOctagon");
      return {};
    }
  } else {
    logger::warn("restrain_shape: unsupported room shape type");
    return {};
  }
  double cutLineDistance = -1;
  int restrainingLineNo = -1;
  for (int obstacleLineNo = 0; obstacleLineNo < 8; obstacleLineNo++) {
    double currentDistance = signedLineDistance(obstacleShape, obstacleLineNo, *shapeToBeContained);
    if (currentDistance > cutLineDistance) {
      if (obstacleSegmentTouchesInside(obstacleShape, obstacleLineNo, *roomShape)) {
        cutLineDistance = currentDistance;
        restrainingLineNo = obstacleLineNo;
      }
    }
  }
  if (cutLineDistance >= 0) {
    planar::IntOctagonPtr restrainedShape =
        calcOutsideRestrainedShape(obstacleShape, restrainingLineNo, *roomShape);
    result.push_back(newRoom(restrainedShape, incompleteRoom.getLayer(), shapeToBeContained));
    return result;
  }
  if (shapeToBeContained->dimension() < 1) {
    return result;
  }
  restrainingLineNo = -1;
  for (int obstacleLineNo = 0; obstacleLineNo < 8; obstacleLineNo++) {
    if (obstacleSegmentTouchesInside(obstacleShape, obstacleLineNo, *roomShape)) {
      planar::LinePtr currentLine = obstacleShape.borderLine(obstacleLineNo);
      if (shapeToBeContained->sideOf(*currentLine) == planar::Side::COLLINEAR) {
        restrainingLineNo = obstacleLineNo;
        break;
      }
    }
  }
  if (restrainingLineNo < 0) {
    return result;
  }
  planar::IntOctagonPtr restrainedShape =
      calcOutsideRestrainedShape(obstacleShape, restrainingLineNo, *roomShape);
  if (restrainedShape->dimension() == 2) {
    planar::IntOctagonPtr newShapeToBeContained = shapeToBeContained->intersection(*restrainedShape);
    if (newShapeToBeContained->dimension() > 0) {
      result.push_back(newRoom(restrainedShape, incompleteRoom.getLayer(), newShapeToBeContained));
    }
  }
  planar::IntOctagonPtr restPiece = calcInsideRestrainedShape(obstacleShape, restrainingLineNo, *roomShape);
  if (restPiece->dimension() >= 2) {
    planar::TileShapePtr restShapeToBeContained = shapeToBeContained->intersection(*restPiece);
    if (restShapeToBeContained->dimension() >= 0) {
      auto restIncompleteRoom = newRoom(restPiece, incompleteRoom.getLayer(), restShapeToBeContained);
      IncompleteRooms rest = restrainShape(*restIncompleteRoom, obstacleShape);
      result.insert(result.end(), rest.begin(), rest.end());
    }
  }
  return result;
}

planar::IntOctagonPtr ShapeSearchTree45Degree::calcOutsideRestrainedShape(
    const planar::IntOctagon& obstacleShape, int obstacleLineNo, const planar::IntOctagon& roomShape) const {
  int lx = roomShape.leftX;
  int ly = roomShape.bottomY;
  int rx = roomShape.rightX;
  int uy = roomShape.topY;
  int ulx = roomShape.upperLeftDiagonalX;
  int lrx = roomShape.lowerRightDiagonalX;
  int llx = roomShape.lowerLeftDiagonalX;
  int urx = roomShape.upperRightDiagonalX;
  switch (obstacleLineNo) {
    case 0: uy = obstacleShape.bottomY; break;
    case 2: lx = obstacleShape.rightX; break;
    case 4: ly = obstacleShape.topY; break;
    case 6: rx = obstacleShape.leftX; break;
    case 1: ulx = obstacleShape.lowerRightDiagonalX; break;
    case 3: llx = obstacleShape.upperRightDiagonalX; break;
    case 5: lrx = obstacleShape.upperLeftDiagonalX; break;
    case 7: urx = obstacleShape.lowerLeftDiagonalX; break;
    default:
      logger::warn("ShapeSearchTree45Degree.calc_outside_restrained_shape: obstacleLineNo out of range");
  }
  planar::IntOctagon result(lx, ly, rx, uy, ulx, lrx, llx, urx);
  return result.normalize();
}

planar::IntOctagonPtr ShapeSearchTree45Degree::calcInsideRestrainedShape(
    const planar::IntOctagon& obstacleShape, int obstacleLineNo, const planar::IntOctagon& roomShape) const {
  int lx = roomShape.leftX;
  int ly = roomShape.bottomY;
  int rx = roomShape.rightX;
  int uy = roomShape.topY;
  int ulx = roomShape.upperLeftDiagonalX;
  int lrx = roomShape.lowerRightDiagonalX;
  int llx = roomShape.lowerLeftDiagonalX;
  int urx = roomShape.upperRightDiagonalX;
  switch (obstacleLineNo) {
    case 0: ly = obstacleShape.bottomY; break;
    case 2: rx = obstacleShape.rightX; break;
    case 4: uy = obstacleShape.topY; break;
    case 6: lx = obstacleShape.leftX; break;
    case 1: lrx = obstacleShape.lowerRightDiagonalX; break;
    case 3: urx = obstacleShape.upperRightDiagonalX; break;
    case 5: ulx = obstacleShape.upperLeftDiagonalX; break;
    case 7: llx = obstacleShape.lowerLeftDiagonalX; break;
    default:
      logger::warn("ShapeSearchTree45Degree.calc_inside_restrained_shape: obstacleLineNo out of range");
  }
  planar::IntOctagon result(lx, ly, rx, uy, ulx, lrx, llx, urx);
  return result.normalize();
}

// ------------------------------------------------------------------------------------------
// ShapeSearchTree90Degree
// ------------------------------------------------------------------------------------------

ShapeSearchTree::IncompleteRooms ShapeSearchTree90Degree::completeShape(
    const IncompleteFreeSpaceExpansionRoom& room, int netNumber, const SearchTreeObject* ignoreObject,
    const planar::TileShapePtr& ignoreShape) {
  ReentrantReadWriteLock::ReadGuard lock(treeLock());
  auto shapeToBeContained = std::dynamic_pointer_cast<const planar::IntBox>(room.getContainedShape());
  if (shapeToBeContained == nullptr) {
    logger::warn("BoxShapeSearchTree.complete_shape: unexpected shapeToBeContained");
    return {};
  }
  if (this->root == nullptr) {
    return {};
  }
  planar::IntBoxPtr startShape = board->getBoundingBox();
  if (room.getShape() != nullptr) {
    auto roomBox = std::dynamic_pointer_cast<const planar::IntBox>(room.getShape());
    if (roomBox == nullptr) {
      logger::warn("BoxShapeSearchTree.complete_shape: startShape of type IntBox expected");
      return {};
    }
    startShape = roomBox->intersection(*startShape);
  }
  planar::IntBoxPtr boundingShape = startShape;
  int roomLayer = room.getLayer();
  IncompleteRooms result;
  result.push_back(newRoom(startShape, roomLayer, shapeToBeContained));
  std::vector<TreeNode*> stack;
  stack.push_back(this->root.get());
  for (;;) {
    TreeNode* currentNode = popNode(stack);
    if (currentNode == nullptr) {
      break;
    }
    if (!currentNode->boundingShape->intersects(*boundingShape)) {
      continue;
    }
    if (auto* currentLeaf = currentNode->isLeaf ? static_cast<Leaf*>(currentNode) : nullptr) {
      auto* currentObject = fastCast<SearchTreeObject>(currentLeaf->object);
      int shapeIndex = currentLeaf->shapeIndexInObject;
      bool isObstacle = currentObject->isTraceObstacle(netNumber, shapeIndex);
      bool sameLayer = currentObject->shapeLayer(shapeIndex) == roomLayer;
      bool ignoredObject = currentObject == ignoreObject;
      if (isObstacle && sameLayer && !ignoredObject) {
        planar::IntBoxPtr currentObjectShape = currentObject->getTreeShape(*this, shapeIndex)->boundingBox();
        IncompleteRooms newResult;
        planar::IntBoxPtr newBoundingShape = planar::IntBox::EMPTY();
        bool hadRoomsBeforeObstacle = !result.empty();
        for (const IncompleteRoomPtr& currentRoom : result) {
          auto currentShape = std::static_pointer_cast<const planar::IntBox>(currentRoom->getShape());
          if (currentShape->overlaps(*currentObjectShape)) {
            if (fastCast<CompleteFreeSpaceExpansionRoom>(currentObject) != nullptr &&
                ignoreShape != nullptr) {
              planar::IntBoxPtr intersection = currentShape->intersection(*currentObjectShape);
              if (ignoreShape->contains(*intersection)) {
                if (!ignoreShape->contains(*currentShape)) {
                  newResult.push_back(currentRoom);
                  newBoundingShape = newBoundingShape->unionWith(*currentShape);
                }
                continue;
              }
            }
            IncompleteRooms newRestrainedShapes = restrainShape(*currentRoom, *currentObjectShape);
            newResult.insert(newResult.end(), newRestrainedShapes.begin(), newRestrainedShapes.end());
            for (const IncompleteRoomPtr& tmpShape : newResult) {
              newBoundingShape = newBoundingShape->unionWith(*tmpShape->getShape()->boundingBox());
            }
          } else {
            newResult.push_back(currentRoom);
            newBoundingShape = newBoundingShape->unionWith(*currentShape->boundingBox());
          }
        }
        if (hadRoomsBeforeObstacle && newResult.empty()) {
          traceBlocked(netNumber, roomLayer, *shapeToBeContained, currentObject, *currentObjectShape);
        }
        result = std::move(newResult);
        boundingShape = newBoundingShape;
      }
    } else {
      auto* inner = static_cast<InnerNode*>(currentNode);
      stack.push_back(inner->firstChild.get());
      stack.push_back(inner->secondChild.get());
    }
  }
  return result;
}

ShapeSearchTree::IncompleteRooms ShapeSearchTree90Degree::restrainShape(
    const IncompleteFreeSpaceExpansionRoom& incompleteRoom, const planar::IntBox& obstacleShape) {
  IncompleteRooms result;
  planar::TileShapePtr containedShape = incompleteRoom.getContainedShape();
  if (containedShape == nullptr || containedShape->isEmpty()) {
    logger::trace("BoxShapeSearchTree.restrain_shape: shapeToBeContained is empty");
    return result;
  }
  planar::IntBoxPtr roomShape = incompleteRoom.getShape()->boundingBox();
  planar::IntBoxPtr shapeToBeContained = containedShape->boundingBox();
  int cutLineDistance = 0;
  planar::IntBoxPtr restrainedShape;
  const auto& rll = *roomShape->ll;
  const auto& rur = *roomShape->ur;
  const auto& oll = *obstacleShape.ll;
  const auto& our = *obstacleShape.ur;
  const auto& cll = *shapeToBeContained->ll;
  const auto& cur = *shapeToBeContained->ur;
  if (rll.x < our.x && rur.x > our.x && rur.y > oll.y && rll.y < our.y) {
    int currentDistance = cll.x - our.x;
    if (currentDistance > cutLineDistance) {
      cutLineDistance = currentDistance;
      restrainedShape = std::make_shared<planar::IntBox>(our.x, rll.y, rur.x, rur.y);
    }
  }
  if (rll.x < oll.x && rur.x > oll.x && rur.y > oll.y && rll.y < our.y) {
    int currentDistance = oll.x - cur.x;
    if (currentDistance > cutLineDistance) {
      cutLineDistance = currentDistance;
      restrainedShape = std::make_shared<planar::IntBox>(rll.x, rll.y, oll.x, rur.y);
    }
  }
  if (rll.y < oll.y && rur.y > oll.y && rur.x > oll.x && rll.x < our.x) {
    int currentDistance = oll.y - cur.y;
    if (currentDistance > cutLineDistance) {
      cutLineDistance = currentDistance;
      restrainedShape = std::make_shared<planar::IntBox>(rll.x, rll.y, rur.x, oll.y);
    }
  }
  if (rll.y < our.y && rur.y > our.y && rur.x > oll.x && rll.x < our.x) {
    int currentDistance = cll.y - our.y;
    if (currentDistance > cutLineDistance) {
      cutLineDistance = currentDistance;
      restrainedShape = std::make_shared<planar::IntBox>(rll.x, our.y, rur.x, rur.y);
    }
  }
  if (restrainedShape != nullptr) {
    result.push_back(newRoom(restrainedShape, incompleteRoom.getLayer(), shapeToBeContained));
    return result;
  }
  planar::IntBoxPtr is = shapeToBeContained->intersection(obstacleShape);
  if (is->isEmpty()) {
    logger::warn(
        "BoxShapeSearchTree.restrain_shape: Intersection between obstacleShape"
        " and shapeToBeContained expected");
    return result;
  }
  const auto& ill = *is->ll;
  const auto& iur = *is->ur;
  planar::IntBoxPtr newShape1;
  planar::IntBoxPtr newShape2;
  if (ill.x > rll.x && ill.x == oll.x && ill.x < rur.x) {
    newShape1 = std::make_shared<planar::IntBox>(rll.x, rll.y, ill.x, rur.y);
    newShape2 = std::make_shared<planar::IntBox>(ill.x, rll.y, rur.x, rur.y);
  } else if (iur.x > rll.x && iur.x == our.x && iur.x < rur.x) {
    newShape2 = std::make_shared<planar::IntBox>(rll.x, rll.y, iur.x, rur.y);
    newShape1 = std::make_shared<planar::IntBox>(iur.x, rll.y, rur.x, rur.y);
  } else if (ill.y > rll.y && ill.y == oll.y && ill.y < rur.y) {
    newShape1 = std::make_shared<planar::IntBox>(rll.x, rll.y, rur.x, ill.y);
    newShape2 = std::make_shared<planar::IntBox>(rll.x, ill.y, rur.x, rur.y);
  } else if (iur.y > rll.y && iur.y == our.y && iur.y < rur.y) {
    newShape2 = std::make_shared<planar::IntBox>(rll.x, rll.y, rur.x, iur.y);
    newShape1 = std::make_shared<planar::IntBox>(rll.x, iur.y, rur.x, rur.y);
  }
  if (newShape1 != nullptr) {
    planar::IntBoxPtr newShapeToBeContained = shapeToBeContained->intersection(*newShape1);
    if (newShapeToBeContained->dimension() > 0) {
      result.push_back(newRoom(newShape1, incompleteRoom.getLayer(), newShapeToBeContained));
      auto newIncompleteRoom = newRoom(newShape2, incompleteRoom.getLayer(),
                                       shapeToBeContained->intersection(*newShape2));
      IncompleteRooms rest = restrainShape(*newIncompleteRoom, obstacleShape);
      result.insert(result.end(), rest.begin(), rest.end());
    }
  }
  return result;
}

}  // namespace freerouting::board::searchtree
