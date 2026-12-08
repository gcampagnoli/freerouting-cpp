// Unit tests for the datastructures port.
#include <boost/test/unit_test.hpp>

#include "freerouting/datastructures/MinAreaTree.hpp"
#include "freerouting/datastructures/PlanarDelaunayTriangulation.hpp"
#include "freerouting/datastructures/UndoableObjects.hpp"
#include "freerouting/geometry/planar/IntBox.hpp"
#include "freerouting/geometry/planar/IntPoint.hpp"
#include "freerouting/geometry/planar/ShapeBoundingDirections.hpp"

#include <algorithm>
#include <set>

using namespace freerouting;
using namespace freerouting::datastructures;
using namespace freerouting::geometry::planar;

namespace {

struct BoxItem : ShapeTree::Storable {
  int id;
  IntBoxPtr box;
  std::vector<ShapeTree::LeafPtr> entries;
  BoxItem(int id, IntBoxPtr box) : id(id), box(std::move(box)) {}
  int compareTo(const ComparableObject& other) const override {
    return id - dynamic_cast<const BoxItem&>(other).id;
  }
  int treeShapeCount(const ShapeTree&) const override { return 1; }
  TileShapePtr getTreeShape(const ShapeTree&, int) const override { return box; }
  void setSearchTreeEntries(std::vector<ShapeTree::LeafPtr> e, const ShapeTree&) override {
    entries = std::move(e);
  }
};

struct Value : UndoableObjects::Storable {
  int key;
  int payload;
  Value(int key, int payload) : key(key), payload(payload) {}
  int compareTo(const ComparableObject& other) const override {
    return key - dynamic_cast<const Value&>(other).key;
  }
  std::shared_ptr<UndoableObjects::Storable> clone() const override {
    return std::make_shared<Value>(key, payload);
  }
};

std::vector<int> readAll(const UndoableObjects& objs) {
  std::vector<int> result;
  auto it = objs.startReadObject();
  while (auto o = objs.readObject(it)) result.push_back(std::dynamic_pointer_cast<Value>(o)->key);
  return result;
}

struct PointItem : PlanarDelaunayTriangulation::Storable {
  PointPtr p;
  PointItem(int x, int y) : p(IntPoint::make(x, y)) {}
  std::vector<PointPtr> getTriangulationCorners() const override { return {p}; }
};

}  // namespace

BOOST_AUTO_TEST_CASE(min_area_tree_overlaps_and_remove) {
  MinAreaTree tree(FortyfiveDegreeBoundingDirections::INSTANCE());
  std::vector<std::unique_ptr<BoxItem>> items;
  for (int i = 0; i < 20; i++) {
    items.push_back(std::make_unique<BoxItem>(i, IntBox::make(i * 10, 0, i * 10 + 5, 5)));
    tree.insert(*items.back());
  }
  BOOST_TEST(tree.size() == 20);
  auto hits = tree.overlaps(*IntBox::make(12, 1, 33, 2));
  std::set<int> ids;
  for (auto* leaf : hits) ids.insert(dynamic_cast<BoxItem*>(leaf->object)->id);
  BOOST_TEST((ids == std::set<int>{1, 2, 3}));

  tree.remove(items[2]->entries);
  BOOST_TEST(tree.size() == 19);
  ids.clear();
  for (auto* leaf : tree.overlaps(*IntBox::make(12, 1, 33, 2))) {
    ids.insert(dynamic_cast<BoxItem*>(leaf->object)->id);
  }
  BOOST_TEST((ids == std::set<int>{1, 3}));
  BOOST_TEST(tree.toArray().size() == 19u);
}

BOOST_AUTO_TEST_CASE(undoable_objects_undo_redo) {
  UndoableObjects objs;
  auto a = std::make_shared<Value>(1, 10);
  auto b = std::make_shared<Value>(2, 20);
  objs.insert(b);
  objs.insert(a);
  BOOST_TEST((readAll(objs) == std::vector<int>{1, 2}));

  objs.generateSnapshot();
  auto c = std::make_shared<Value>(3, 30);
  objs.insert(c);
  objs.saveForUndo(a);
  a->payload = 11;
  BOOST_TEST(objs.deleteObject(b));
  BOOST_TEST((readAll(objs) == std::vector<int>{1, 3}));

  UndoableObjects::ObjectList cancelled, restored;
  BOOST_TEST(objs.undo(&cancelled, &restored));
  BOOST_TEST((readAll(objs) == std::vector<int>{1, 2}));
  auto it = objs.startReadObject();
  BOOST_TEST(std::dynamic_pointer_cast<Value>(objs.readObject(it))->payload == 10);

  BOOST_TEST(objs.redo(nullptr, nullptr));
  BOOST_TEST((readAll(objs) == std::vector<int>{1, 3}));
  it = objs.startReadObject();
  BOOST_TEST(std::dynamic_pointer_cast<Value>(objs.readObject(it))->payload == 11);
  BOOST_TEST(!objs.redo(nullptr, nullptr));
}

BOOST_AUTO_TEST_CASE(delaunay_square_with_center) {
  std::vector<PointItem> pts{{0, 0}, {100, 0}, {100, 100}, {0, 100}, {50, 50}};
  std::vector<const PlanarDelaunayTriangulation::Storable*> objs;
  for (auto& p : pts) objs.push_back(&p);
  PlanarDelaunayTriangulation tri(objs);
  BOOST_TEST(tri.validate());
  auto edges = tri.getEdgeLines();
  // 4 sides + 4 spokes to the center.
  BOOST_TEST(edges.size() == 8u);
  int spokes = 0;
  for (auto& e : edges) {
    if (e.startObject == &pts[4] || e.endObject == &pts[4]) spokes++;
  }
  BOOST_TEST(spokes == 4);
  // Deterministic: same input, same output order.
  PlanarDelaunayTriangulation tri2(objs);
  auto edges2 = tri2.getEdgeLines();
  BOOST_REQUIRE(edges2.size() == edges.size());
  for (size_t i = 0; i < edges.size(); i++) {
    BOOST_TEST(edges[i].startObject == edges2[i].startObject);
    BOOST_TEST(edges[i].endObject == edges2[i].endObject);
  }
}
