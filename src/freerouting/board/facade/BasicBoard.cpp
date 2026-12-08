// Port of app.freerouting.board.facade.BasicBoard, BoardItemRepository,
// BoardConnectivityQueries and BoardSnapshotManager.

#include "freerouting/FastCast.hpp"
#include "freerouting/board/facade/BasicBoard.hpp"

#include "freerouting/board/actions/ItemSelectionFilter.hpp"
#include "freerouting/board/model/items/ComponentOutline.hpp"
#include "freerouting/board/model/items/ConductionArea.hpp"
#include "freerouting/board/model/items/ObstacleArea.hpp"
#include "freerouting/board/model/items/Pin.hpp"
#include "freerouting/board/model/items/Via.hpp"
#include "freerouting/board/model/structure/BoardOutline.hpp"
#include "freerouting/board/model/trace/PolylineTrace.hpp"
#include "freerouting/board/searchtree/SearchTreeManager.hpp"
#include "freerouting/board/searchtree/ShapeSearchTree.hpp"
#include "freerouting/board/state/BoardObservers.hpp"
#include "freerouting/board/state/Communication.hpp"
#include "freerouting/core/library/BoardLibrary.hpp"
#include "freerouting/java_compat.hpp"
#include "freerouting/core/library/Padstack.hpp"
#include "freerouting/drc/NetRoutingLedger.hpp"
#include "freerouting/geometry/planar/Area.hpp"
#include "freerouting/geometry/planar/FloatPoint.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/IntOctagon.hpp"
#include "freerouting/geometry/planar/IntVector.hpp"
#include "freerouting/geometry/planar/Polyline.hpp"
#include "freerouting/geometry/planar/TileShape.hpp"
#include "freerouting/geometry/planar/Vector.hpp"
#include "freerouting/logger/FRLogger.hpp"
#include "freerouting/rules/Net.hpp"

#include <algorithm>
#include <cstdlib>
#include <typeinfo>
#include <cstring>
#include <iomanip>
#include <sstream>
#include <stdexcept>

namespace freerouting::board::facade {

using namespace geometry::planar;
using model::items::ComponentObstacleArea;
using model::items::ComponentOutline;
using model::items::ItemPtr;
using model::items::ObstacleArea;
using model::items::ViaObstacleArea;
using model::items::WireObstacleArea;
using logger = freerouting::logger::FRLogger;

namespace {

template <class T>
std::vector<T*> itemsOfType(const datastructures::UndoableObjects& itemList) {
  std::vector<T*> result;
  auto it = itemList.startReadObject();
  for (;;) {
    auto current = itemList.readObject(it);
    if (!current) break;
    if (auto* typed = dynamic_cast<T*>(current.get())) result.push_back(typed);
  }
  return result;
}

}  // namespace

BasicBoard::BasicBoard(IntBoxPtr boundingBox, model::structure::LayerStructurePtr layerStructure,
                       const std::vector<PolylineShapePtr>& outlineShapes, int outlineClClassNo,
                       std::unique_ptr<rules::BoardRules> rules,
                       std::unique_ptr<state::Communication> communication)
    : rules(std::move(rules)),
      library(std::make_unique<core::library::BoardLibrary>()),
      layerStructure(std::move(layerStructure)),
      communication(std::move(communication)),
      boundingBox(std::move(boundingBox)),
      updateBox_(IntBox::EMPTY()) {
  searchTreeManager = std::make_unique<searchtree::SearchTreeManager>(this);
  this->rules->nets.setBoard(this);
  insertOutline(outlineShapes, outlineClClassNo);
}

BasicBoard::BasicBoard(const BasicBoard& source, CopyTag)
    : rules(source.rules->deepCopy()),
      library(source.library),
      layerStructure(source.layerStructure),
      communication(source.communication->copyForBoard()),
      boundingBox(source.boundingBox),
      preExistingClearanceViolationsCount(source.preExistingClearanceViolationsCount),
      updateBox_(IntBox::EMPTY()),
      maxTraceHalfWidth_(source.maxTraceHalfWidth_),
      minTraceHalfWidth_(source.minTraceHalfWidth_) {
  components.copyFrom(source.components);
  // Java BasicBoard.readObject: default hole to hole spacing for old serialized boards.
  if (rules->getMinHoleToHole() <= 0) {
    rules->setMinHoleToHole(static_cast<int>(javaRound(
        250.0 * std::max(1, communication->resolution) /
        model::structure::scale(1.0, communication->unit, model::structure::Unit::UM))));
  }
  searchTreeManager = std::make_unique<searchtree::SearchTreeManager>(this);
  rules->nets.setBoard(this);
  // Port only: the copies adopt the default tree shapes of their source items where these are a
  // pure function of the copied geometry and rules (traces, drill items, an up to date outline),
  // instead of calculating them again. FREEROUTING_VERIFY_COPY_SHAPES recalculates and compares.
  const searchtree::ShapeSearchTree& sourceTree = source.searchTreeManager->getDefaultTree();
  const searchtree::ShapeSearchTree& copyTree = searchTreeManager->getDefaultTree();
  bool sameTree = typeid(sourceTree) == typeid(copyTree) &&
                  sourceTree.compensatedClearanceClassNo == copyTree.compensatedClearanceClassNo;
  static const bool verifyShapes = std::getenv("FREEROUTING_VERIFY_COPY_SHAPES") != nullptr;
  std::vector<std::pair<Item*, Item*>> seeded;
  for (Item* sourceItem : source.getItems()) {
    auto copy = std::static_pointer_cast<Item>(sourceItem->clone());
    copy->board = this;
    copy->smallestClearance = sourceItem->smallestClearance;
    itemList.insert(copy);
    if (!sameTree) continue;
    bool reusable = dynamic_cast<model::trace::PolylineTrace*>(sourceItem) != nullptr ||
                    dynamic_cast<model::items::DrillItem*>(sourceItem) != nullptr;
    if (auto* outline = dynamic_cast<BoardOutline*>(sourceItem)) reusable = outline->treeShapesReusableForCopy();
    if (!reusable) continue;
    const Item::TileShapes* shapes = sourceItem->peekPrecalculatedTreeShapes(sourceTree);
    if (shapes == nullptr) continue;
    if (verifyShapes) {
      seeded.emplace_back(sourceItem, copy.get());
      continue;
    }
    copy->seedPrecalculatedTreeShapes(*shapes, copyTree);
  }
  for (const auto& [sourceItem, copy] : seeded) {
    const Item::TileShapes& expected = *sourceItem->peekPrecalculatedTreeShapes(sourceTree);
    bool same = copy->treeShapeCount(copyTree) == static_cast<int>(expected.size());
    for (size_t i = 0; same && i < expected.size(); i++) {
      TileShapePtr a = copy->getTreeShape(copyTree, static_cast<int>(i));
      const auto& e = expected[i];
      if (!a || !e) {
        same = !a && !e;
        continue;
      }
      same = a->borderLineCount() == e->borderLineCount();
      for (int c = 0; same && c < a->borderLineCount(); c++) same = a->corner(c)->equals(*e->corner(c));
    }
    if (!same) {
      logger::warn("FREEROUTING_VERIFY_COPY_SHAPES: tree shapes differ for item " + std::to_string(sourceItem->getId()));
    }
  }
  for (Item* item : getItems()) {
    searchTreeManager->insert(*item);
  }
}

BasicBoard::~BasicBoard() {
  // Items must not touch the search trees while the board is destroyed.
  for (Item* item : getItems()) item->clearSearchTreeEntries();
  for (auto& item : graveyard_) item->clearSearchTreeEntries();
}

// ------------------------------------------------------------------------------------------
// caches and revisions
// ------------------------------------------------------------------------------------------

const BasicBoard::ItemSet& BasicBoard::cachedNormalContacts(Item& item) {
  int64_t version = itemList.getContentVersion();
  if (normalContactCacheVersion_ != version) {
    normalContactCache_.clear();
    normalContactCacheVersion_ = version;
  }
  auto found = normalContactCache_.find(&item);
  if (found != normalContactCache_.end()) return found->second;
  return normalContactCache_.emplace(&item, item.getNormalContacts()).first->second;
}

drc::NetRoutingLedger& BasicBoard::routingLedger() {
  if (!routingLedger_) routingLedger_ = std::make_unique<drc::NetRoutingLedger>(this);
  return *routingLedger_;
}

void BasicBoard::incrementRevision() {
  revision_++;
  if (!journalEnabled_) return;
  if (pendingUnknown_ || !pendingBox_) {
    journalChange(nullptr, 0, -1);
  } else {
    journalChange(pendingBox_, pendingFirstLayer_, pendingLastLayer_);
  }
  pendingBox_ = nullptr;
  pendingFirstLayer_ = INT_MAX;
  pendingLastLayer_ = INT_MIN;
  pendingUnknown_ = false;
}

void BasicBoard::incrementRevision(Item& item) {
  noteChange(item);
  incrementRevision();
}

void BasicBoard::noteChange(Item& item) {
  if (!journalEnabled_) return;
  IntBoxPtr box = item.boundingBox();
  if (!box) {
    pendingUnknown_ = true;
    return;
  }
  noteChange(*box, item.firstLayer(), item.lastLayer());
}

void BasicBoard::noteChange(const IntBox& box, int firstLayer, int lastLayer) {
  if (!journalEnabled_) return;
  pendingBox_ = !pendingBox_ ? box.selfBox() : pendingBox_->unionWith(box);
  pendingFirstLayer_ = std::min(pendingFirstLayer_, firstLayer);
  pendingLastLayer_ = std::max(pendingLastLayer_, lastLayer);
}

void BasicBoard::noteUnknownChange() {
  if (!journalEnabled_) return;
  pendingUnknown_ = true;
}

void BasicBoard::journalChange(const IntBoxPtr& box, int firstLayer, int lastLayer) {
  if (changeRevisions_.empty()) {
    changeRevisions_.assign(CHANGE_JOURNAL_SIZE, INT_MIN);
    changeBoxes_.assign(CHANGE_JOURNAL_SIZE, nullptr);
    changeFirstLayers_.assign(CHANGE_JOURNAL_SIZE, 0);
    changeLastLayers_.assign(CHANGE_JOURNAL_SIZE, 0);
  }
  auto slot = static_cast<size_t>(((revision_ % CHANGE_JOURNAL_SIZE) + CHANGE_JOURNAL_SIZE) %
                                  CHANGE_JOURNAL_SIZE);
  changeRevisions_[slot] = revision_;
  changeBoxes_[slot] = box;
  changeFirstLayers_[slot] = firstLayer;
  changeLastLayers_[slot] = lastLayer;
}

bool BasicBoard::changedSince(int sinceRevision, int layer, const IntBox& box) {
  if (sinceRevision == revision_) return false;
  if (!journalEnabled_) {
    journalEnabled_ = true;
    return true;
  }
  if (changeRevisions_.empty() || sinceRevision > revision_ ||
      revision_ - sinceRevision > CHANGE_JOURNAL_SIZE) {
    return true;
  }
  for (int r = sinceRevision + 1; r <= revision_; r++) {
    auto slot =
        static_cast<size_t>(((r % CHANGE_JOURNAL_SIZE) + CHANGE_JOURNAL_SIZE) % CHANGE_JOURNAL_SIZE);
    if (changeRevisions_[slot] != r || !changeBoxes_[slot]) return true;
    if (layer >= changeFirstLayers_[slot] && layer <= changeLastLayers_[slot] &&
        changeBoxes_[slot]->intersects(box)) {
      return true;
    }
  }
  return false;
}

void BasicBoard::noteNetAssignmentChanged() {
  netAssignmentChangeCount_++;
  itemList.noteContentChange();
  if (routingLedger_) routingLedger_->invalidate();
}

std::string BasicBoard::getHash() {
  // FNV-1a over the ids and geometry of the traces and vias, in item list order.
  uint64_t hash = 1469598103934665603ULL;
  auto mix = [&hash](const void* data, size_t size) {
    const auto* bytes = static_cast<const unsigned char*>(data);
    for (size_t i = 0; i < size; i++) {
      hash ^= bytes[i];
      hash *= 1099511628211ULL;
    }
  };
  auto mixInt = [&mix](int64_t value) { mix(&value, sizeof(value)); };
  auto mixPoint = [&mix](const Point& point) {
    FloatPoint p = point.toFloat();
    mix(&p.x, sizeof(p.x));
    mix(&p.y, sizeof(p.y));
  };
  for (Trace* trace : getTraces()) {
    mixInt(trace->getId());
    mixInt(trace->getLayer());
    mixInt(trace->getHalfWidth());
    for (int net : trace->netNumbers) mixInt(net);
    if (auto* polylineTrace = dynamic_cast<PolylineTrace*>(trace)) {
      const Polyline& polyline = *polylineTrace->polyline();
      for (int i = 0; i < polyline.cornerCount(); i++) mixPoint(*polyline.corner(i));
    }
  }
  for (Via* via : getVias()) {
    mixInt(via->getId());
    for (int net : via->netNumbers) mixInt(net);
    mixPoint(*via->getCenter());
  }
  std::ostringstream out;
  out << std::hex << std::setw(16) << std::setfill('0') << hash;
  return out.str();
}

int BasicBoard::diffTraces(BasicBoard& compareTo) {
  int result = 0;
  std::set<int> traceIds;
  for (Trace* trace : getTraces()) traceIds.insert(trace->getId());
  for (Trace* trace : compareTo.getTraces()) {
    if (traceIds.count(trace->getId()) == 0) {
      result++;
    } else {
      traceIds.erase(trace->getId());
    }
  }
  return result + static_cast<int>(traceIds.size());
}

// ------------------------------------------------------------------------------------------
// insertion
// ------------------------------------------------------------------------------------------

BasicBoard::PolylineTrace* BasicBoard::insertTraceWithoutCleaning(
    const PolylinePtr& polyline, int layer, int halfWidth, const std::vector<int>& netNumbers,
    int clearanceClass, FixedState fixedState) {
  if (polyline->cornerCount() < 2) return nullptr;
  auto newTrace = std::make_shared<PolylineTrace>(polyline, layer, halfWidth, netNumbers,
                                                  clearanceClass, 0, 0, fixedState, this);
  if (newTrace->firstCorner()->equals(*newTrace->lastCorner())) {
    if (static_cast<int>(fixedState) < static_cast<int>(FixedState::USER_FIXED)) return nullptr;
  }
  insertItem(newTrace);
  if (newTrace->netsNormal()) {
    maxTraceHalfWidth_ = std::max(maxTraceHalfWidth_, halfWidth);
    minTraceHalfWidth_ = std::min(minTraceHalfWidth_, halfWidth);
  }
  return newTrace.get();
}

void BasicBoard::insertTrace(const PolylinePtr& polyline, int layer, int halfWidth,
                             const std::vector<int>& netNumbers, int clearanceClass,
                             FixedState fixedState) {
  PolylineTrace* newTrace = insertTraceWithoutCleaning(polyline, layer, halfWidth, netNumbers,
                                                       clearanceClass, fixedState);
  if (newTrace == nullptr) return;
  IntOctagonPtr clipShape = normalizeClipShape(layer);
  try {
    newTrace->normalize(clipShape.get());
  } catch (const std::exception& e) {
    logger::warn(
        std::string("A trace segment could not be normalized and was skipped. Affected net may "
                    "have an unrouted connection. Cause: ") +
        e.what());
    logger::debug(std::string("BasicBoard.insert_trace_segment: normalization exception "
                              "detail: ") +
                  e.what());
  }
}

void BasicBoard::insertTrace(const std::vector<PointPtr>& points, int layer, int halfWidth,
                             const std::vector<int>& netNumbers, int clearanceClassIndex,
                             FixedState fixedState) {
  for (const auto& point : points) {
    if (!boundingBox->contains(*point)) {
      logger::warn("LayeredBoard.insert_trace: input point out of range");
    }
  }
  insertTrace(Polyline::make(points), layer, halfWidth, netNumbers, clearanceClassIndex,
              fixedState);
}

BasicBoard::Via* BasicBoard::insertVia(core::library::Padstack* padstack, const PointPtr& center,
                                       const std::vector<int>& netNumbers,
                                       int clearanceClassIndex, FixedState fixedState,
                                       bool attachAllowed) {
  auto newVia = std::make_shared<Via>(padstack, center, netNumbers, clearanceClassIndex, 0, 0,
                                      fixedState, attachAllowed, this);
  insertItem(newVia);
  for (int i = padstack->fromLayer(); i <= padstack->toLayer(); i++) {
    for (int currentNetNumber : netNumbers) splitTraces(center, i, currentNetNumber);
  }
  return newVia.get();
}

BasicBoard::Via* BasicBoard::insertEscapeVia(core::library::Padstack* padstack,
                                             const PointPtr& center,
                                             const std::vector<int>& netNumbers,
                                             int clearanceClassIndex, FixedState fixedState,
                                             int smdLayer) {
  auto newVia = std::make_shared<Via>(padstack, center, netNumbers, clearanceClassIndex, 0, 0,
                                      fixedState, true, this);
  newVia->isEscapeVia = true;
  newVia->escapeViaSmdLayer = smdLayer;
  insertItem(newVia);
  for (int i = padstack->fromLayer(); i <= padstack->toLayer(); i++) {
    for (int currentNetNumber : netNumbers) splitTraces(center, i, currentNetNumber);
  }
  return newVia.get();
}

BasicBoard::Pin* BasicBoard::insertPin(int componentId, int pinIndex,
                                       const std::vector<int>& netNumbers,
                                       int clearanceClassIndex, FixedState fixedState) {
  auto newPin = std::make_shared<Pin>(componentId, pinIndex, netNumbers, clearanceClassIndex, 0,
                                      fixedState, this);
  insertItem(newPin);
  return newPin.get();
}

ObstacleArea* BasicBoard::insertObstacle(const AreaPtr& area, int layer, int clearanceClassIndex,
                                         FixedState fixedState) {
  if (!area) {
    logger::warn("BasicBoard.insert_obstacle: area is null");
    return nullptr;
  }
  auto obs = std::make_shared<ObstacleArea>(area, layer, Vector::ZERO(), 0, false,
                                            std::vector<int>{}, clearanceClassIndex, 0, 0, "",
                                            fixedState, this);
  insertItem(obs);
  return obs.get();
}

ObstacleArea* BasicBoard::insertObstacle(const AreaPtr& area, int layer,
                                         const std::vector<int>& netNumbers,
                                         int clearanceClassIndex, int componentId,
                                         const std::string& name, FixedState fixedState) {
  if (!area) {
    logger::warn("BasicBoard.insert_obstacle: area is null");
    return nullptr;
  }
  auto obs = std::make_shared<ObstacleArea>(area, layer, Vector::ZERO(), 0, false, netNumbers,
                                            clearanceClassIndex, 0, componentId, name, fixedState,
                                            this);
  insertItem(obs);
  return obs.get();
}

ObstacleArea* BasicBoard::insertObstacle(const AreaPtr& area, int layer,
                                         const VectorPtr& translation, double rotationInDegree,
                                         bool sideChanged, int clearanceClassIndex,
                                         int componentId, const std::string& name,
                                         FixedState fixedState) {
  if (!area) {
    logger::warn("BasicBoard.insert_obstacle: area is null");
    return nullptr;
  }
  auto obs = std::make_shared<ObstacleArea>(area, layer, translation, rotationInDegree,
                                            sideChanged, std::vector<int>{}, clearanceClassIndex,
                                            0, componentId, name, fixedState, this);
  insertItem(obs);
  return obs.get();
}

ViaObstacleArea* BasicBoard::insertViaObstacle(const AreaPtr& area, int layer,
                                               int clearanceClassIndex, FixedState fixedState) {
  if (!area) {
    logger::warn("BasicBoard.insert_via_obstacle: area is null");
    return nullptr;
  }
  auto obs = std::make_shared<ViaObstacleArea>(area, layer, Vector::ZERO(), 0, false,
                                               std::vector<int>{}, clearanceClassIndex, 0, 0, "",
                                               fixedState, this);
  insertItem(obs);
  return obs.get();
}

ViaObstacleArea* BasicBoard::insertViaObstacle(const AreaPtr& area, int layer,
                                               const VectorPtr& translation,
                                               double rotationInDegree, bool sideChanged,
                                               int clearanceClassIndex, int componentId,
                                               const std::string& name, FixedState fixedState) {
  if (!area) {
    logger::warn("BasicBoard.insert_via_obstacle: area is null");
    return nullptr;
  }
  auto obs = std::make_shared<ViaObstacleArea>(area, layer, translation, rotationInDegree,
                                               sideChanged, std::vector<int>{},
                                               clearanceClassIndex, 0, componentId, name,
                                               fixedState, this);
  insertItem(obs);
  return obs.get();
}

WireObstacleArea* BasicBoard::insertWireObstacle(const AreaPtr& area, int layer,
                                                 int clearanceClassIndex, FixedState fixedState) {
  if (!area) {
    logger::warn("BasicBoard.insert_wire_obstacle: area is null");
    return nullptr;
  }
  auto obs = std::make_shared<WireObstacleArea>(area, layer, Vector::ZERO(), 0, false,
                                                std::vector<int>{}, clearanceClassIndex, 0, 0, "",
                                                fixedState, this);
  insertItem(obs);
  return obs.get();
}

WireObstacleArea* BasicBoard::insertWireObstacle(const AreaPtr& area, int layer,
                                                 const VectorPtr& translation,
                                                 double rotationInDegree, bool sideChanged,
                                                 int clearanceClassIndex, int componentId,
                                                 const std::string& name, FixedState fixedState) {
  if (!area) {
    logger::warn("BasicBoard.insert_wire_obstacle: area is null");
    return nullptr;
  }
  auto obs = std::make_shared<WireObstacleArea>(area, layer, translation, rotationInDegree,
                                                sideChanged, std::vector<int>{},
                                                clearanceClassIndex, 0, componentId, name,
                                                fixedState, this);
  insertItem(obs);
  return obs.get();
}

ComponentObstacleArea* BasicBoard::insertComponentObstacle(const AreaPtr& area, int layer,
                                                           int clearanceClassIndex,
                                                           FixedState fixedState) {
  if (!area) {
    logger::warn("BasicBoard.insert_component_obstacle: area is null");
    return nullptr;
  }
  auto obs = std::make_shared<ComponentObstacleArea>(area, layer, Vector::ZERO(), 0, false,
                                                     clearanceClassIndex, 0, 0, "", fixedState,
                                                     this);
  insertItem(obs);
  return obs.get();
}

ComponentObstacleArea* BasicBoard::insertComponentObstacle(
    const AreaPtr& area, int layer, const VectorPtr& translation, double rotationInDegree,
    bool sideChanged, int clearanceClassIndex, int componentId, const std::string& name,
    FixedState fixedState) {
  if (!area) {
    logger::warn("BasicBoard.insert_component_obstacle: area is null");
    return nullptr;
  }
  auto obs = std::make_shared<ComponentObstacleArea>(area, layer, translation, rotationInDegree,
                                                     sideChanged, clearanceClassIndex, 0,
                                                     componentId, name, fixedState, this);
  insertItem(obs);
  return obs.get();
}

ComponentOutline* BasicBoard::insertComponentOutline(const AreaPtr& area, bool isFront,
                                                     const VectorPtr& translation,
                                                     double rotationInDegree, int componentId,
                                                     bool isCourtyard, bool isFabrication,
                                                     bool isClosed, FixedState fixedState) {
  if (!area) {
    logger::warn("BasicBoard.insert_component_outline: area is null");
    return nullptr;
  }
  if (!area->isBounded()) {
    logger::warn("BasicBoard.insert_component_outline: area is not bounded");
    return nullptr;
  }
  auto outline = std::make_shared<ComponentOutline>(area, isFront, translation, rotationInDegree,
                                                    0, componentId, isCourtyard, isFabrication,
                                                    isClosed, fixedState, this);
  insertItem(outline);
  return outline.get();
}

BasicBoard::ConductionArea* BasicBoard::insertConductionArea(const AreaPtr& area, int layer,
                                                             const std::vector<int>& netNumbers,
                                                             int clearanceClassIndex,
                                                             bool isObstacle,
                                                             FixedState fixedState) {
  if (!area) {
    logger::warn("BasicBoard.insert_conduction_area: area is null");
    return nullptr;
  }
  auto c = std::make_shared<ConductionArea>(area, layer, Vector::ZERO(), 0, false, netNumbers,
                                            clearanceClassIndex, 0, 0, "", isObstacle, fixedState,
                                            this);
  insertItem(c);
  return c.get();
}

BasicBoard::BoardOutline* BasicBoard::insertOutline(
    const std::vector<PolylineShapePtr>& outlineShapes, int clearanceClassIndex) {
  auto result = std::make_shared<BoardOutline>(outlineShapes, clearanceClassIndex, 0, this);
  insertItem(result);
  return result.get();
}

void BasicBoard::insertItem(const ItemPtr& itemPtr) {
  if (!itemPtr) return;
  Item& item = *itemPtr;
  if (!rules || item.clearanceClassIndex() < 0 ||
      item.clearanceClassIndex() >= rules->clearanceMatrix.getClassCount()) {
    logger::warn("LayeredBoard.insert_item: clearanceClass no out of range");
    item.setClearanceClassIndex(0);
  }
  item.board = this;
  itemList.insert(itemPtr);
  searchTreeManager->insert(item);
  if (communication && communication->observers) communication->observers->notifyNew(item);
  additionalUpdateAfterChange(item);
  incrementRevision(item);
  routingLedger().noteInserted(item);

  if (auto* pin = dynamic_cast<Pin*>(&item)) {
    BoardOutline* outline = getOutline();
    if (outline != nullptr) {
      outline->invalidateEdgePinNets();
      if (outline->needsEdgeWindow(*pin)) outline->updateSlicesToTraceWidths();
    }
  } else if (dynamic_cast<BoardOutline*>(&item) != nullptr) {
    BoardOutline* outline = getOutline();
    if (outline != nullptr) outline->invalidateEdgePinNets();
  }
}

void BasicBoard::expandBoundingBoxToIncludeAllItems() {
  IntBoxPtr bounds = boundingBox;
  bool changed = false;
  for (Item* item : getItems()) {
    IntBoxPtr itemBox = item->boundingBox();
    if (itemBox && !itemBox->isEmpty() && !bounds->contains(*itemBox)) {
      bounds = bounds->unionWith(*itemBox);
      changed = true;
    }
  }
  if (changed) {
    boundingBox = bounds->offset(1000);
    BoardOutline* outline = getOutline();
    if (outline != nullptr) outline->invalidateEdgePinNets();
  }
}

// ------------------------------------------------------------------------------------------
// removal
// ------------------------------------------------------------------------------------------

void BasicBoard::bury(Item& item) { graveyard_.push_back(item.shared_from_this()); }

void BasicBoard::clearGraveyard() {
  std::vector<ItemPtr> kept;
  for (auto& item : graveyard_) {
    // Still referenced by the undo history (or elsewhere): keep it parked.
    if (item.use_count() > 1) kept.push_back(std::move(item));
  }
  graveyard_ = std::move(kept);
}

void BasicBoard::removeItemFromRepository(Item& item, bool forMove) {
  if (item.isDeletionForbidden() && !(forMove && item.getComponentId() > 0)) return;
  additionalUpdateAfterChange(item);
  searchTreeManager->remove(item);
  bury(item);
  itemList.deleteObject(item.shared_from_this());
  if (communication && communication->observers) communication->observers->notifyDeleted(item);
  incrementRevision(item);
  routingLedger().noteRemoved(item);
}

void BasicBoard::removeItem(Item& item) {
  removeItemFromRepository(item, false);
  if (dynamic_cast<Pin*>(&item) != nullptr || dynamic_cast<BoardOutline*>(&item) != nullptr) {
    invalidateEdgePinNetCache();
  }
}

void BasicBoard::detachItemForMove(Item& item) {
  if (item.isUserFixed() ||
      (item.getComponentId() > 0 && components.get(item.getComponentId())->positionFixed)) {
    throw std::invalid_argument("Fixed items cannot be detached for a move");
  }
  removeItemFromRepository(item, true);
  if (dynamic_cast<Pin*>(&item) != nullptr || dynamic_cast<BoardOutline*>(&item) != nullptr) {
    invalidateEdgePinNetCache();
  }
}

bool BasicBoard::removeIfCycle(Trace& trace) {
  if (!trace.isOnTheBoard() || trace.isDeletionForbidden()) return false;
  if (!trace.isCycle()) return false;
  ItemSet connectionItems = trace.getConnectionItems();
  if (connectionItems.count(&trace) == 0) return false;
  keepJunctionVias(connectionItems);
  int currentLayer = trace.getLayer();
  std::vector<int> currentNetNumbers = trace.netNumbers;
  std::array<PointPtr, 2> endCorners{trace.firstCorner(), trace.lastCorner()};
  std::array<bool, 2> tailAtEndpointBefore{};
  for (size_t i = 0; i < 2; i++) {
    tailAtEndpointBefore[i] =
        getTraceTail(endCorners[i], currentLayer, currentNetNumbers) != nullptr;
  }
  removeItems(connectionItems);
  for (size_t i = 0; i < 2; i++) {
    if (!tailAtEndpointBefore[i]) {
      Trace* tail = getTraceTail(endCorners[i], currentLayer, currentNetNumbers);
      if (tail != nullptr) {
        ItemSet tailItems = tail->getConnectionItems();
        keepJunctionVias(tailItems);
        removeItems(tailItems);
      }
    }
  }
  return true;
}

void BasicBoard::keepJunctionVias(ItemSet& connectionItems) {
  ItemSet walked = connectionItems;
  for (auto it = connectionItems.begin(); it != connectionItems.end();) {
    auto* via = dynamic_cast<Via*>(*it);
    bool touchesOutside = false;
    if (via != nullptr) {
      for (Item* contact : via->getNormalContacts()) {
        if (walked.count(contact) == 0) {
          touchesOutside = true;
          break;
        }
      }
    }
    it = touchesOutside ? connectionItems.erase(it) : std::next(it);
  }
}

void BasicBoard::deleteAllTracksAndVias() {
  // As in Java BasicBoard: only the item list is changed (not the search trees).
  for (Item* item : getItems()) {
    if (dynamic_cast<Trace*>(item) != nullptr || dynamic_cast<Via*>(item) != nullptr) {
      bury(*item);
      itemList.deleteObject(item->shared_from_this());
    }
  }
}

void BasicBoard::unfillConductionAreas() {
  rules->setIgnoreConduction(true);
  for (ConductionArea* area : getConductionAreas()) {
    area->setIsFilled(false);
    area->setIsObstacle(false);
  }
  searchTreeManager->reinsertTreeItems();
}

// ------------------------------------------------------------------------------------------
// queries (BoardItemRepository / BoardConnectivityQueries)
// ------------------------------------------------------------------------------------------

BasicBoard::BoardOutline* BasicBoard::getOutline() {
  int64_t stamp = itemList.getVersion();
  if (stamp != outlineStamp_) {
    std::vector<BoardOutline*> outlines = itemsOfType<BoardOutline>(itemList);
    outline_ = outlines.empty() ? nullptr : outlines.front();
    outlineStamp_ = stamp;
  }
  return outline_;
}

void BasicBoard::invalidateEdgePinNetCache() {
  BoardOutline* outline = getOutline();
  if (outline != nullptr) {
    outline->invalidateEdgePinNets();
    outline->updateSlicesToTraceWidths();
  }
}

BasicBoard::Item* BasicBoard::getItem(int id) {
  int64_t stamp = itemList.getVersion();
  if (stamp != idMapStamp_) {
    idMap_.clear();
    for (Item* item : getItems()) idMap_[item->getId()] = item;
    idMapStamp_ = stamp;
  }
  auto found = idMap_.find(id);
  return found == idMap_.end() ? nullptr : found->second;
}

std::vector<BasicBoard::Item*> BasicBoard::getItems() const { return itemsOfType<Item>(itemList); }

const std::map<int, std::vector<BasicBoard::Item*>>& BasicBoard::getConnectableIndex() {
  int64_t currentStamp = itemList.getVersion() + getNetAssignmentChangeCount();
  if (connectableItemsStamp_ != currentStamp) {
    connectableItemsByNet_.clear();
    for (Item* item : getItems()) {
      if (!item->isConnectableType()) continue;
      for (int i = 0; i < item->netCount(); i++) {
        connectableItemsByNet_[item->getNetNumber(i)].push_back(item);
      }
    }
    connectableItemsStamp_ = currentStamp;
  }
  return connectableItemsByNet_;
}

std::vector<BasicBoard::Item*> BasicBoard::getConnectableItems(int netNumber) {
  const auto& index = getConnectableIndex();
  auto found = index.find(netNumber);
  return found == index.end() ? std::vector<Item*>{} : found->second;
}

int BasicBoard::connectableItemCount(int netNumber) {
  const auto& index = getConnectableIndex();
  auto found = index.find(netNumber);
  return found == index.end() ? 0 : static_cast<int>(found->second.size());
}

std::vector<BasicBoard::Item*> BasicBoard::getComponentItems(int componentId) const {
  std::vector<Item*> result;
  for (Item* item : getItems()) {
    if (item->getComponentId() == componentId) result.push_back(item);
  }
  return result;
}

std::vector<BasicBoard::Pin*> BasicBoard::getComponentPins(int componentId) const {
  std::vector<Pin*> result;
  for (Pin* pin : getPins()) {
    if (pin->getComponentId() == componentId) result.push_back(pin);
  }
  return result;
}

BasicBoard::Pin* BasicBoard::getPin(int componentId, int pinIndex) const {
  for (Pin* pin : getPins()) {
    if (pin->getComponentId() == componentId && pin->pinIndex == pinIndex) return pin;
  }
  return nullptr;
}

std::vector<BasicBoard::ConductionArea*> BasicBoard::getConductionAreas() const {
  return itemsOfType<ConductionArea>(itemList);
}

BasicBoard::ItemSet BasicBoard::powerLayerPlanes(const std::vector<Item*>& items) const {
  ItemSet result;
  for (Item* item : items) {
    auto* area = dynamic_cast<ConductionArea*>(item);
    if (area != nullptr && area->getComponentId() <= 0 &&
        !layerStructure->layers[static_cast<size_t>(area->getLayer())].isSignal) {
      result.insert(area);
    }
  }
  return result;
}

std::vector<BasicBoard::Pin*> BasicBoard::getPins() const { return itemsOfType<Pin>(itemList); }

int BasicBoard::getPinCount() const { return static_cast<int>(getPins().size()); }

std::vector<BasicBoard::Pin*> BasicBoard::getSmdPins() const {
  std::vector<Pin*> result;
  for (Pin* pin : getPins()) {
    if (pin->firstLayer() == pin->lastLayer()) result.push_back(pin);
  }
  return result;
}

std::vector<BasicBoard::Via*> BasicBoard::getVias() const { return itemsOfType<Via>(itemList); }

int BasicBoard::getViaCount() const { return static_cast<int>(getVias().size()); }

std::vector<BasicBoard::Trace*> BasicBoard::getTraces() const {
  return itemsOfType<Trace>(itemList);
}

double BasicBoard::cumulativeTraceLength() const {
  double result = 0;
  for (Trace* trace : getTraces()) result += trace->getLength();
  return result;
}

std::vector<BasicBoard::ItemSet> BasicBoard::getConnectedSets(int netNumber) {
  std::vector<ItemSet> result;
  if (netNumber <= 0) return result;
  std::vector<Item*> connectable = getConnectableItems(netNumber);
  ItemSet itemsToHandle(connectable.begin(), connectable.end());
  while (!itemsToHandle.empty()) {
    Item* currentItem = *itemsToHandle.begin();
    ItemSet nextConnectedSet = currentItem->getConnectedSet(netNumber);
    for (Item* item : nextConnectedSet) itemsToHandle.erase(item);
    // Java removeAll on a TreeSet: an item that is not in its own connected set is never removed.
    if (nextConnectedSet.count(currentItem) == 0) itemsToHandle.erase(currentItem);
    result.push_back(std::move(nextConnectedSet));
  }
  return result;
}

int BasicBoard::getNon45DegreeTraceCount() const {
  int count = 0;
  for (Trace* trace : getTraces()) {
    auto* polylineTrace = dynamic_cast<PolylineTrace*>(trace);
    if (polylineTrace != nullptr && !polylineTrace->polyline()->isMultipleOf45Degree()) ++count;
  }
  return count;
}

// ------------------------------------------------------------------------------------------
// trace maintenance
// ------------------------------------------------------------------------------------------

bool BasicBoard::combineTraces(int netNumber) {
  bool result = false;
  bool somethingChanged = true;
  while (somethingChanged) {
    somethingChanged = false;
    for (Item* currentItem : getItems()) {
      if ((netNumber < 0 || currentItem->containsNet(netNumber)) && currentItem->isOnTheBoard()) {
        auto* trace = dynamic_cast<Trace*>(currentItem);
        if (trace != nullptr && trace->combine()) {
          somethingChanged = true;
          result = true;
          break;
        }
      }
    }
  }
  return result;
}

std::string BasicBoard::netNameForLog(int netNumber) const {
  rules::Net* net = rules ? rules->nets.get(netNumber) : nullptr;
  return net != nullptr ? net->name : std::to_string(netNumber);
}

bool BasicBoard::normalizeTraces(int netNumber) {
  if (normalizeSuppressedNetNos_.count(netNumber) > 0) {
    logger::debug("BasicBoard.normalizeTraces: skipping net '" + netNameForLog(netNumber) +
                  "' because normalization already hit the oscillation cap on this board "
                  "candidate.");
    return false;
  }
  bool result = false;
  bool somethingChanged = true;
  int iterationCount = 0;
  while (somethingChanged) {
    if (++iterationCount > MAX_NORMALIZE_ITERATIONS) {
      logger::warn("BasicBoard.normalizeTraces: reached " +
                   std::to_string(MAX_NORMALIZE_ITERATIONS) + " iterations for net '" +
                   netNameForLog(netNumber) +
                   "' â€” stopping to prevent hang. The board geometry for this net may be "
                   "oscillating (split/combine cycle); traces are kept as-is and further "
                   "normalization for this net is suppressed on this board candidate.");
      normalizeSuppressedNetNos_.insert(netNumber);
      break;
    }
    somethingChanged = false;
    std::vector<PolylineTrace*> netTraces;
    for (Item* currentItem : getItems()) {
      auto* currentTrace = dynamic_cast<PolylineTrace*>(currentItem);
      if (currentTrace != nullptr && currentItem->containsNet(netNumber) &&
          currentItem->isOnTheBoard()) {
        netTraces.push_back(currentTrace);
      }
    }
    for (PolylineTrace* currentTrace : netTraces) {
      if (!currentTrace->isOnTheBoard()) continue;
      if (currentTrace->normalize(nullptr)) {
        somethingChanged = true;
        result = true;
      } else if (!currentTrace->isUserFixed() && removeIfCycle(*currentTrace)) {
        somethingChanged = true;
        result = true;
      }
    }
  }
  return result;
}

bool BasicBoard::normalizeAllTraces() {
  bool result = false;
  // Java HashMap<Integer, ...>: small integer keys iterate in ascending order.
  std::map<int, std::vector<PolylineTrace*>> tracesByNet;
  for (Item* currentItem : getItems()) {
    auto* currentTrace = dynamic_cast<PolylineTrace*>(currentItem);
    if (currentTrace != nullptr && currentItem->isOnTheBoard()) {
      for (int netNumber : currentTrace->netNumbers) tracesByNet[netNumber].push_back(currentTrace);
    }
  }
  for (auto& [netNumber, netTraces] : tracesByNet) {
    bool somethingChanged = true;
    int iterationCount = 0;
    while (somethingChanged) {
      if (++iterationCount > MAX_NORMALIZE_ITERATIONS) {
        logger::warn("BasicBoard.normalize_all_traces: reached " +
                     std::to_string(MAX_NORMALIZE_ITERATIONS) + " iterations for net '" +
                     netNameForLog(netNumber) + "' â€” stopping to prevent hang.");
        break;
      }
      somethingChanged = false;
      for (PolylineTrace* currentTrace : netTraces) {
        if (!currentTrace->isOnTheBoard()) continue;
        if (currentTrace->normalize(nullptr)) {
          somethingChanged = true;
          result = true;
        } else if (!currentTrace->isUserFixed() && removeIfCycle(*currentTrace)) {
          somethingChanged = true;
          result = true;
        }
      }
      if (somethingChanged) {
        netTraces.clear();
        for (Item* currentItem : getItems()) {
          auto* currentTrace = dynamic_cast<PolylineTrace*>(currentItem);
          if (currentTrace != nullptr && currentItem->containsNet(netNumber) &&
              currentItem->isOnTheBoard()) {
            netTraces.push_back(currentTrace);
          }
        }
      }
    }
  }
  return result;
}

bool BasicBoard::splitTraces(const PointPtr& location, int layer, int netNumber) {
  actions::ItemSelectionFilter filter{actions::ItemSelectionFilter::SelectableChoices::TRACES};
  ItemSet pickedItems = pickItems(location, layer, &filter);
  IntOctagonPtr locationShape = TileShape::getInstance(*location)->boundingOctagon();
  bool traceSplit = false;
  for (Item* currentItem : pickedItems) {
    auto* currentTrace = static_cast<Trace*>(currentItem);
    if (currentTrace->containsNet(netNumber)) {
      std::list<PolylineTrace*> splitPieces = currentTrace->split(locationShape.get());
      if (splitPieces.size() != 1) traceSplit = true;
    }
  }
  return traceSplit;
}

BasicBoard::Trace* BasicBoard::getTraceTail(const PointPtr& location, int layer,
                                            const std::vector<int>& netNumbers) {
  IntBoxPtr pointShape = TileShape::getInstance(*location);
  ObjectSet foundItems = overlappingObjects(*pointShape, layer);
  for (searchtree::SearchTreeObject* currentObject : foundItems) {
    auto* currentTrace = dynamic_cast<Trace*>(currentObject);
    if (currentTrace == nullptr) continue;
    if (!currentTrace->netsEqual(netNumbers) || currentTrace->hasInteriorContacts()) continue;
    if (currentTrace->firstCorner()->equals(*location)) {
      if (currentTrace->getStartContacts().empty()) return currentTrace;
    }
    if (currentTrace->lastCorner()->equals(*location)) {
      if (currentTrace->getEndContacts().empty()) return currentTrace;
    }
  }
  return nullptr;
}

BasicBoard::Item* BasicBoard::makeConductive(ObstacleArea& area, int netNumber) {
  auto newItem = std::make_shared<ConductionArea>(
      area.getRelativeArea(), area.getLayer(), area.getTranslation(), area.getRotationInDegree(),
      area.getSideChanged(), std::vector<int>{netNumber}, area.clearanceClassIndex(), 0,
      area.getComponentId(), area.name, true, area.getFixedState(), this);
  removeItem(area);
  insertItem(newItem);
  return newItem.get();
}

// ------------------------------------------------------------------------------------------
// geometric queries
// ------------------------------------------------------------------------------------------

BasicBoard::ObjectSet BasicBoard::overlappingObjects(const ConvexShape& shape, int layer) {
  return searchTreeManager->getDefaultTree().overlappingObjects(&shape, layer);
}

BasicBoard::ItemSet BasicBoard::overlappingItemsWithClearance(const ConvexShape& shape, int layer,
                                                              const std::vector<int>& ignoreNetNos,
                                                              int clearanceClass) {
  return searchTreeManager->getDefaultTree().overlappingItemsWithClearance(&shape, layer,
                                                                           ignoreNetNos,
                                                                           clearanceClass);
}

BasicBoard::ItemSet BasicBoard::overlappingItems(const Area& area, int layer) {
  ItemSet result;
  for (const auto& tile : area.splitToConvex()) {
    for (searchtree::SearchTreeObject* overlap : overlappingObjects(*tile, layer)) {
      if (auto* item = fastCast<Item>(overlap)) result.insert(item);
    }
  }
  return result;
}

bool BasicBoard::checkShape(const Area& shape, int layer, const std::vector<int>& netNumbers,
                            int clearanceClassIndex) {
  searchtree::ShapeSearchTree& defaultTree = searchTreeManager->getDefaultTree();
  for (const auto& currentShape : shape.splitToConvex()) {
    if (!currentShape->isContainedIn(*boundingBox)) return false;
    int compensation = defaultTree.clearanceCompensationValue(clearanceClassIndex, layer);
    TileShapePtr queryShape =
        compensation == 0 ? currentShape : as<TileShape>(currentShape->enlarge(compensation));
    ObjectSet obstacles;
    defaultTree.overlappingObjectsWithClearance(queryShape.get(), layer, netNumbers,
                                                clearanceClassIndex, obstacles);
    for (searchtree::SearchTreeObject* currentObject : obstacles) {
      bool isObstacle = true;
      for (int netNo : netNumbers) {
        if (!currentObject->isObstacle(netNo)) isObstacle = false;
      }
      if (isObstacle) return false;
    }
  }
  return true;
}

bool BasicBoard::checkTraceShape(const TileShapePtr& shape, int layer,
                                 const std::vector<int>& netNumbers, int clearanceClassIndex,
                                 const std::set<Pin*, datastructures::ComparableLess>* contactPins) {
  if (!shape->isContainedIn(*boundingBox)) return false;
  searchtree::ShapeSearchTree& defaultTree = searchTreeManager->getDefaultTree();
  std::vector<searchtree::ShapeSearchTree::TreeEntry> treeEntries;
  defaultTree.overlappingTreeEntriesWithClearance(shape.get(), layer, {}, clearanceClassIndex,
                                                  treeEntries);
  for (const auto& currentTreeEntry : treeEntries) {
    auto* currentItem = fastCast<Item>(currentTreeEntry.object);
    if (currentItem == nullptr) continue;
    if (contactPins != nullptr) {
      auto* asPin = dynamic_cast<Pin*>(currentItem);
      if (asPin != nullptr && contactPins->count(asPin) > 0) continue;
      if (asPin != nullptr) return false;
    }
    bool isObstacle = true;
    if (auto* outline = dynamic_cast<BoardOutline*>(currentItem)) {
      isObstacle = !outline->exemptsTrace(currentTreeEntry.shapeIndexInObject, netNumbers);
    } else {
      for (int netNo : netNumbers) {
        if (!currentItem->isTraceObstacle(netNo, currentTreeEntry.shapeIndexInObject)) {
          isObstacle = false;
        }
      }
    }
    if (isObstacle && dynamic_cast<PolylineTrace*>(currentItem) != nullptr &&
        contactPins != nullptr) {
      TileShapePtr intersection;
      for (Pin* currentContactPin : *contactPins) {
        if (currentContactPin->netCount() <= 1 || !currentContactPin->sharesNet(*currentItem)) {
          continue;
        }
        if (!intersection) {
          TileShapePtr obstacleTraceShape =
              currentItem->getTileShape(currentTreeEntry.shapeIndexInObject);
          intersection = shape->intersection(*obstacleTraceShape);
        }
        TileShapePtr pinShape = currentContactPin->getTileShapeOnLayer(layer);
        if (pinShape->containsApprox(*intersection)) {
          isObstacle = false;
          break;
        }
      }
    }
    if (isObstacle) return false;
  }
  return true;
}

bool BasicBoard::checkPolylineTrace(const PolylinePtr& polyline, int layer, int penHalfWidth,
                                    const std::vector<int>& netNumbers, int clearanceClassIndex) {
  auto tmpTrace = std::make_shared<PolylineTrace>(polyline, layer, penHalfWidth, netNumbers,
                                                  clearanceClassIndex, 0, 0, FixedState::UNFIXED,
                                                  this);
  auto contactPins = tmpTrace->touchingPinsAtEndCorners();
  for (int i = 0; i < tmpTrace->tileShapeCount(); i++) {
    if (!checkTraceShape(tmpTrace->getTileShape(i), layer, netNumbers, clearanceClassIndex,
                         &contactPins)) {
      return false;
    }
  }
  return true;
}

BasicBoard::ItemSet BasicBoard::pickItems(const PointPtr& location, int layer,
                                          const actions::ItemSelectionFilter* filter) {
  IntBoxPtr pointShape = TileShape::getInstance(*location);
  ItemSet result;
  for (searchtree::SearchTreeObject* currentObject : overlappingObjects(*pointShape, layer)) {
    auto* item = fastCast<Item>(currentObject);
    if (item != nullptr && (filter == nullptr || item->isSelectedByFilter(*filter))) {
      result.insert(item);
    }
  }
  return result;
}

bool BasicBoard::contains(const Point& point) const { return point.isContainedIn(*boundingBox); }

int BasicBoard::clearanceValue(int class1, int class2, int layer) const {
  if (!rules) return 0;
  return rules->clearanceMatrix.getValue(class1, class2, layer, true);
}

IntBoxPtr BasicBoard::getBoundingBox(const std::vector<Item*>& items) const {
  IntBoxPtr result = IntBox::EMPTY();
  for (Item* currentItem : items) result = result->unionWith(*currentItem->boundingBox());
  return result;
}

void BasicBoard::resetGraphicsUpdateBox() { updateBox_ = IntBox::EMPTY(); }

void BasicBoard::joinGraphicsUpdateBox(const IntBox& box) {
  if (!updateBox_) resetGraphicsUpdateBox();
  updateBox_ = updateBox_->unionWith(box);
}

void BasicBoard::startNotifyObservers() {
  if (communication && communication->observers) communication->observers->activate();
}

void BasicBoard::endNotifyObservers() {
  if (communication && communication->observers) communication->observers->deactivate();
}

bool BasicBoard::observersActive() const {
  return communication && communication->observers && communication->observers->isActive();
}

// ------------------------------------------------------------------------------------------
// undo / redo / snapshots
// ------------------------------------------------------------------------------------------

bool BasicBoard::undo(std::set<int>* changedNets) {
  components.undo(communication ? communication->observers.get() : nullptr);
  datastructures::UndoableObjects::ObjectList cancelledObjects;
  datastructures::UndoableObjects::ObjectList restoredObjects;
  bool result = itemList.undo(&cancelledObjects, &restoredObjects);
  applyUndoRedoSideEffects(cancelledObjects, restoredObjects, changedNets);
  return result;
}

bool BasicBoard::redo(std::set<int>* changedNets) {
  components.redo(communication ? communication->observers.get() : nullptr);
  datastructures::UndoableObjects::ObjectList cancelledObjects;
  datastructures::UndoableObjects::ObjectList restoredObjects;
  bool result = itemList.redo(&cancelledObjects, &restoredObjects);
  applyUndoRedoSideEffects(cancelledObjects, restoredObjects, changedNets);
  return result;
}

void BasicBoard::applyUndoRedoSideEffects(
    const datastructures::UndoableObjects::ObjectList& cancelledObjects,
    const datastructures::UndoableObjects::ObjectList& restoredObjects,
    std::set<int>* changedNets) {
  for (const auto& object : cancelledObjects) {
    auto* currentItem = fastCast<Item>(object.get());
    searchTreeManager->remove(*currentItem);
    bury(*currentItem);
    routingLedger().noteRemoved(*currentItem);
    if (communication && communication->observers) {
      communication->observers->notifyDeleted(*currentItem);
    }
    if (changedNets != nullptr) {
      for (int i = 0; i < currentItem->netCount(); i++) {
        changedNets->insert(currentItem->getNetNumber(i));
      }
    }
  }
  for (const auto& object : restoredObjects) {
    auto* currentItem = fastCast<Item>(object.get());
    currentItem->board = this;
    searchTreeManager->insert(*currentItem);
    routingLedger().noteInserted(*currentItem);
    currentItem->clearAutorouteInfo();
    if (communication && communication->observers) {
      communication->observers->notifyNew(*currentItem);
    }
    if (changedNets != nullptr) {
      for (int i = 0; i < currentItem->netCount(); i++) {
        changedNets->insert(currentItem->getNetNumber(i));
      }
    }
  }
  invalidateEdgePinNetCache();
}

void BasicBoard::generateSnapshot() {
  itemList.generateSnapshot();
  components.generateSnapshot();
}

bool BasicBoard::popSnapshot() {
  bool itemPopped = itemList.popSnapshot();
  bool componentPopped = components.popSnapshot();
  return itemPopped && componentPopped;
}

void BasicBoard::areThereItemsOnInactiveLayer(const std::vector<bool>& layerActive) {
  if (getLayerCount() <= 2) return;
  for (Trace* trace : getTraces()) {
    auto* currentItem = dynamic_cast<PolylineTrace*>(trace);
    if (currentItem != nullptr && !layerActive[static_cast<size_t>(currentItem->getLayer())]) {
      logger::warn("There is an item on an inactive layer.");
      break;
    }
  }
}

void BasicBoard::awaitPostLoad() {
  if (postLoadFuture.valid()) {
    try {
      postLoadFuture.get();
    } catch (const std::exception& e) {
      logger::warn(std::string("Exception while waiting for post-load processing: ") + e.what());
    }
  }
}

}  // namespace freerouting::board::facade
