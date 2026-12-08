#pragma once
// Port of app.freerouting.drc.ClearanceBaseline: a geometric snapshot of clearance violations,
// so later violation lists can be split into unchanged and new-or-changed ones.
// Item class names (Java getClass().getName()) are typeid names.

#include "freerouting/drc/ClearanceViolation.hpp"

#include <memory>
#include <string>
#include <vector>

namespace freerouting::drc {

class ClearanceBaseline {
 public:
  explicit ClearanceBaseline(const std::vector<ClearanceViolation>& violations);

  int countNewOrChanged(const std::vector<ClearanceViolation>& violations) const;
  std::vector<ClearanceViolation> getNewOrChanged(const std::vector<ClearanceViolation>& violations) const;

  struct ShapeGeometry {
    int layer;
    bool hasShape;
    std::vector<geometry::planar::IntPointPtr> corners;
    bool matches(const ShapeGeometry& other) const;
  };
  struct ItemGeometry {
    std::string type;
    std::vector<int> nets;
    std::vector<ShapeGeometry> shapes;
    bool matches(const ItemGeometry* other) const;
  };
  struct Entry {
    const ItemGeometry* first;
    const ItemGeometry* second;
    int layer;
    double expected;
    double actual;
    bool matches(const Entry& other) const;
  };

 private:
  static void capture(const std::vector<ClearanceViolation>& violations, std::vector<std::shared_ptr<ItemGeometry>>& store,
                      std::vector<Entry>& entries);

  std::vector<std::shared_ptr<ItemGeometry>> geometries_;
  std::vector<Entry> entries_;
};

}  // namespace freerouting::drc
