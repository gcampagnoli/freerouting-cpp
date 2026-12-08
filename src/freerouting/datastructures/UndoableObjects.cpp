// Port of app.freerouting.datastructures.UndoableObjects
#include "freerouting/datastructures/UndoableObjects.hpp"

#include "freerouting/logger/FRLogger.hpp"

#include <algorithm>

namespace freerouting::datastructures {

using logger::FRLogger;

UndoableObjects::UndoableObjectNode* UndoableObjects::newNode(StorablePtr object, int level) {
  arena_.push_back(std::make_unique<UndoableObjectNode>(std::move(object), level));
  return arena_.back().get();
}

UndoableObjects::StorablePtr UndoableObjects::readObject(ReadIterator& it) const {
  ObjectMap::const_iterator pos;
  if (!it.lastKey) {
    pos = objects_.begin();
  } else if (it.eraseStamp == eraseCount_) {
    pos = std::next(it.pos);
  } else {
    pos = objects_.upper_bound(*it.lastKey);
  }
  for (; pos != objects_.end(); ++pos) {
    it.lastKey = pos->first;
    it.pos = pos;
    it.eraseStamp = eraseCount_;
    const UndoableObjectNode* currentNode = pos->second;
    if (currentNode != nullptr && currentNode->level <= this->stackLevel_) {
      return currentNode->object;
    }
  }
  it.eraseStamp = -1;
  it.lastKey = std::nullopt;
  if (!objects_.empty()) it.lastKey = objects_.rbegin()->first;  // stay at the end
  return nullptr;
}

void UndoableObjects::insert(const StorablePtr& object) {
  disableRedo();
  ++version_;
  ++contentVersion_;
  objects_[object] = newNode(object, stackLevel_);
  collectGarbage();
}

bool UndoableObjects::deleteObject(const StorablePtr& object) {
  disableRedo();
  std::vector<UndoableObjectNode*>* currentDeleteList =
      deletedObjectsStack_.empty() ? nullptr : &deletedObjectsStack_.back();
  auto found = objects_.find(object);
  if (found == objects_.end() || found->second == nullptr) return false;
  UndoableObjectNode* objectNode = found->second;
  object->traceDelete();
  if (currentDeleteList != nullptr) {
    if (objectNode->level < this->stackLevel_) {
      currentDeleteList->push_back(objectNode);
    } else if (objectNode->undoObject != nullptr) {
      currentDeleteList->push_back(objectNode->undoObject);
    }
  }
  objects_.erase(found);
  ++eraseCount_;
  ++version_;
  ++contentVersion_;
  return true;
}

void UndoableObjects::generateSnapshot() {
  disableRedo();
  deletedObjectsStack_.emplace_back();
  ++stackLevel_;
  ++version_;
}

bool UndoableObjects::undo(ObjectList* cancelledObjects, ObjectList* restoredObjects) {
  if (stackLevel_ == 0) return false;
  for (auto& [key, currentNode] : objects_) {
    if (currentNode->level == stackLevel_) {
      UndoableObjectNode* node = currentNode;
      if (node->undoObject != nullptr) {
        node->undoObject->redoObject = node;
        currentNode = node->undoObject;  // objects.put(node.object, node.undoObject)
        if (restoredObjects != nullptr) restoredObjects->push_back(node->undoObject->object);
      }
      if (cancelledObjects != nullptr) cancelledObjects->push_back(node->object);
    }
  }
  for (UndoableObjectNode* currentDeletedNode :
       deletedObjectsStack_[static_cast<size_t>(stackLevel_ - 1)]) {
    objects_[currentDeletedNode->object] = currentDeletedNode;
    if (restoredObjects != nullptr) restoredObjects->push_back(currentDeletedNode->object);
  }
  --stackLevel_;
  ++version_;
  ++contentVersion_;
  redoPossible_ = true;
  return true;
}

bool UndoableObjects::redo(ObjectList* cancelledObjects, ObjectList* restoredObjects) {
  if (this->stackLevel_ >= static_cast<int>(deletedObjectsStack_.size())) return false;
  ++this->stackLevel_;
  ++version_;
  ++contentVersion_;
  for (auto& [key, currentNode] : objects_) {
    UndoableObjectNode* node = currentNode;
    if (node->redoObject != nullptr && node->redoObject->level == this->stackLevel_) {
      currentNode = node->redoObject;
      if (cancelledObjects != nullptr) cancelledObjects->push_back(node->object);
      if (restoredObjects != nullptr) restoredObjects->push_back(node->redoObject->object);
    } else if (node->level == this->stackLevel_) {
      if (restoredObjects != nullptr) restoredObjects->push_back(node->object);
    }
  }
  for (UndoableObjectNode* currentDeletedNode :
       deletedObjectsStack_[static_cast<size_t>(stackLevel_ - 1)]) {
    while (currentDeletedNode->redoObject != nullptr &&
           currentDeletedNode->redoObject->level <= this->stackLevel_) {
      currentDeletedNode = currentDeletedNode->redoObject;
    }
    ++eraseCount_;
    if (objects_.erase(currentDeletedNode->object) == 0) {
      FRLogger::warn("previous deleted object not found");
    }
    bool removedFromRestored = false;
    if (restoredObjects != nullptr) {
      auto pos = std::find(restoredObjects->begin(), restoredObjects->end(),
                           currentDeletedNode->object);
      if (pos != restoredObjects->end()) {
        restoredObjects->erase(pos);
        removedFromRestored = true;
      }
    }
    if (!removedFromRestored && cancelledObjects != nullptr) {
      cancelledObjects->push_back(currentDeletedNode->object);
    }
  }
  return true;
}

bool UndoableObjects::changesSinceSnapshot(ObjectList& before, ObjectList& after) const {
  if (stackLevel_ == 0) return false;
  for (const auto& [key, node] : objects_) {
    if (node == nullptr || node->level != stackLevel_) continue;
    after.push_back(node->object);
    if (node->undoObject != nullptr && node->undoObject->level < stackLevel_) {
      before.push_back(node->undoObject->object);
    }
  }
  for (const UndoableObjectNode* deleted :
       deletedObjectsStack_[static_cast<size_t>(stackLevel_ - 1)]) {
    before.push_back(deleted->object);
  }
  return true;
}

bool UndoableObjects::popSnapshot() {
  disableRedo();
  if (stackLevel_ == 0) return false;
  for (auto& [key, currentNode] : objects_) {
    if (currentNode->level == stackLevel_ - 1) {
      if (currentNode->redoObject != nullptr && currentNode->redoObject->level == stackLevel_) {
        currentNode->redoObject->undoObject = currentNode->undoObject;
        if (currentNode->undoObject != nullptr) {
          currentNode->undoObject->redoObject = currentNode->redoObject;
        }
      }
    } else if (currentNode->level >= stackLevel_) {
      --currentNode->level;
    }
  }
  size_t deletedObjectsStackSize = deletedObjectsStack_.size();
  if (deletedObjectsStackSize >= 2) {
    auto& fromDeleteList = deletedObjectsStack_[deletedObjectsStackSize - 1];
    auto& toDeleteList = deletedObjectsStack_[deletedObjectsStackSize - 2];
    for (UndoableObjectNode* currentDeletedNode : fromDeleteList) {
      if (currentDeletedNode->level < this->stackLevel_ - 1) {
        toDeleteList.push_back(currentDeletedNode);
      } else if (currentDeletedNode->undoObject != nullptr) {
        toDeleteList.push_back(currentDeletedNode->undoObject);
      }
    }
  }
  deletedObjectsStack_.pop_back();  // Java: remove(size - 1), throws if the stack is empty
  --stackLevel_;
  ++version_;
  collectGarbage();
  return true;
}

void UndoableObjects::saveForUndo(const StorablePtr& object) {
  ++contentVersion_;
  disableRedo();
  auto found = objects_.find(object);
  if (found == objects_.end() || found->second == nullptr) {
    FRLogger::warn("UndoableObjects.save_for_undo: object node not found");
    return;
  }
  UndoableObjectNode* currentNode = found->second;
  if (currentNode->level < this->stackLevel_) {
    UndoableObjectNode* oldNode = newNode(object->clone(), currentNode->level);
    oldNode->undoObject = currentNode->undoObject;
    oldNode->redoObject = currentNode;
    currentNode->undoObject = oldNode;
    currentNode->level = this->stackLevel_;
    collectGarbage();
  }
}

void UndoableObjects::disableRedo() {
  if (!redoPossible_) return;
  redoPossible_ = false;
  if (static_cast<int>(deletedObjectsStack_.size()) > stackLevel_) {
    deletedObjectsStack_.resize(static_cast<size_t>(stackLevel_));
  }
  for (auto it = objects_.begin(); it != objects_.end();) {
    UndoableObjectNode* currentNode = it->second;
    if (currentNode->level > this->stackLevel_) {
      it = objects_.erase(it);
      ++eraseCount_;
      continue;
    }
    if (currentNode->level == this->stackLevel_) currentNode->redoObject = nullptr;
    ++it;
  }
  collectGarbage();
}

void UndoableObjects::collectGarbage(bool force) {
  if (!force && arena_.size() < 2 * arenaSizeAfterLastSweep_ + 1024) return;
  std::vector<UndoableObjectNode*> stack;
  auto markFrom = [&stack](UndoableObjectNode* root) {
    if (root == nullptr || root->marked) return;
    root->marked = true;
    stack.push_back(root);
    while (!stack.empty()) {
      UndoableObjectNode* n = stack.back();
      stack.pop_back();
      for (UndoableObjectNode* next : {n->undoObject, n->redoObject}) {
        if (next != nullptr && !next->marked) {
          next->marked = true;
          stack.push_back(next);
        }
      }
    }
  };
  for (const auto& [key, node] : objects_) markFrom(node);
  for (const auto& list : deletedObjectsStack_) {
    for (UndoableObjectNode* node : list) markFrom(node);
  }
  std::erase_if(arena_, [](const std::unique_ptr<UndoableObjectNode>& n) { return !n->marked; });
  for (auto& n : arena_) n->marked = false;
  arenaSizeAfterLastSweep_ = arena_.size();
}

}  // namespace freerouting::datastructures
