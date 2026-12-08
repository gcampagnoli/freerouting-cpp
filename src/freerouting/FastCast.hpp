#pragma once
// fastCast<T>(p): drop-in replacement for dynamic_cast<T*>(p) in the hot loops of the router.
//
// The board items, search tree objects, expansion rooms and planar shapes are joined by virtual
// inheritance (as the Java interfaces they port). dynamic_cast across virtual bases walks the
// class hierarchy and compares the type names with strcmp; in the maze search it took about a
// third of the autorouter time. For the classes below the root classes (ComparableObject,
// ExpansionRoom, Area) have virtual type queries ("asItem", "asIntOctagon", ...) that return
// the same pointer as dynamic_cast; fastCast uses them when the static type of p has one and
// falls back to dynamic_cast otherwise. The result is always the one dynamic_cast returns.

#include "freerouting/autoroute/expansion/ExpandableObject.hpp"
#include "freerouting/autoroute/expansion/ExpansionRoom.hpp"
#include "freerouting/datastructures/ComparableObject.hpp"
#include "freerouting/geometry/planar/Area.hpp"

#include <type_traits>

namespace freerouting {

namespace fast_cast_detail {

template <class T>
struct Query {};  // no query: fastCast falls back to dynamic_cast

template <>
struct Query<board::searchtree::SearchTreeObject> {
  template <class P>
  static auto get(P* p) -> decltype(p->asSearchTreeObject()) { return p->asSearchTreeObject(); }
};
template <>
struct Query<board::model::items::Item> {
  template <class P>
  static auto get(P* p) -> decltype(p->asItem()) { return p->asItem(); }
};
template <>
struct Query<autoroute::expansion::CompleteFreeSpaceExpansionRoom> {
  template <class P>
  static auto get(P* p) -> decltype(p->asCompleteFreeSpaceExpansionRoom()) {
    return p->asCompleteFreeSpaceExpansionRoom();
  }
};
template <>
struct Query<autoroute::expansion::CompleteExpansionRoom> {
  template <class P>
  static auto get(P* p) -> decltype(p->asCompleteExpansionRoom()) { return p->asCompleteExpansionRoom(); }
};
template <>
struct Query<autoroute::expansion::FreeSpaceExpansionRoom> {
  template <class P>
  static auto get(P* p) -> decltype(p->asFreeSpaceExpansionRoom()) { return p->asFreeSpaceExpansionRoom(); }
};
template <>
struct Query<autoroute::expansion::IncompleteFreeSpaceExpansionRoom> {
  template <class P>
  static auto get(P* p) -> decltype(p->asIncompleteFreeSpaceExpansionRoom()) { return p->asIncompleteFreeSpaceExpansionRoom(); }
};
template <>
struct Query<autoroute::expansion::ObstacleExpansionRoom> {
  template <class P>
  static auto get(P* p) -> decltype(p->asObstacleExpansionRoom()) { return p->asObstacleExpansionRoom(); }
};
template <>
struct Query<autoroute::expansion::ExpansionDoor> {
  template <class P>
  static auto get(P* p) -> decltype(p->asExpansionDoor()) { return p->asExpansionDoor(); }
};
template <>
struct Query<autoroute::expansion::TargetItemExpansionDoor> {
  template <class P>
  static auto get(P* p) -> decltype(p->asTargetItemExpansionDoor()) { return p->asTargetItemExpansionDoor(); }
};
template <>
struct Query<autoroute::drill::ExpansionDrill> {
  template <class P>
  static auto get(P* p) -> decltype(p->asExpansionDrill()) { return p->asExpansionDrill(); }
};
template <>
struct Query<autoroute::drill::DrillPage> {
  template <class P>
  static auto get(P* p) -> decltype(p->asDrillPage()) { return p->asDrillPage(); }
};
template <>
struct Query<geometry::planar::TileShape> {
  template <class P>
  static auto get(P* p) -> decltype(p->asTileShape()) { return p->asTileShape(); }
};
template <>
struct Query<geometry::planar::IntOctagon> {
  template <class P>
  static auto get(P* p) -> decltype(p->asIntOctagon()) { return p->asIntOctagon(); }
};
template <>
struct Query<geometry::planar::IntBox> {
  template <class P>
  static auto get(P* p) -> decltype(p->asIntBox()) { return p->asIntBox(); }
};
template <>
struct Query<geometry::planar::Simplex> {
  template <class P>
  static auto get(P* p) -> decltype(p->asSimplex()) { return p->asSimplex(); }
};

}  // namespace fast_cast_detail

/// Same result as dynamic_cast<T*>(p). T may be const-qualified ("fastCast<const Item>(p)").
template <class T, class From>
T* fastCast(From* p) {
  using Plain = std::remove_cv_t<T>;
  if constexpr (requires { fast_cast_detail::Query<Plain>::get(p); }) {
    // The query result is converted to T* (it fails to compile if it would drop a const, like
    // dynamic_cast).
    return p == nullptr ? nullptr : static_cast<T*>(fast_cast_detail::Query<Plain>::get(p));
  } else {
    return dynamic_cast<T*>(p);
  }
}

}  // namespace freerouting
