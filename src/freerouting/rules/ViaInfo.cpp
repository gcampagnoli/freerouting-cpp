// Port of app.freerouting.rules.ViaRule (methods needing Padstack)
#include "freerouting/rules/ViaInfo.hpp"

#include "freerouting/core/library/Padstack.hpp"

namespace freerouting::rules {

ViaInfoPtr ViaRule::getLayerRange(int fromLayer, int toLayer) const {
  for (const auto& v : list_) {
    if (v->getPadstack()->fromLayer() == fromLayer && v->getPadstack()->toLayer() == toLayer) {
      return v;
    }
  }
  return nullptr;
}

bool ViaRule::swap(const ViaInfo* first, const ViaInfo* second) {
  auto index = [this](const ViaInfo* v) -> int {
    for (size_t i = 0; i < list_.size(); i++) {
      if (list_[i].get() == v) return static_cast<int>(i);
    }
    return -1;
  };
  int index1 = index(first);
  int index2 = index(second);
  if (index1 < 0 || index2 < 0) return false;
  if (index1 == index2) return true;
  std::swap(list_[static_cast<size_t>(index1)], list_[static_cast<size_t>(index2)]);
  return true;
}

}  // namespace freerouting::rules
