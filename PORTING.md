# Freerouting C++ port – conventions

C++ port of Freerouting (Java, `src/main/java/app/freerouting`), file by file.
Build: CMake, C++20, Boost (multiprecision, geometry, test). GUI: gtkmm 4 (last phase).

## Order of work

1. `geometry/planar`, `datastructures`, minimal `logger`
2. `rules`, `core/library`, `board/*`
3. `io/specctra` (DSN read, SES write)
4. `autoroute/*`, `board/optimize`, `drc`, `cli` → command-line router `.dsn` → `.ses`
5. GUI with gtkmm 4 (replaces `gui/*` Swing)

Not ported: `api`, `analytics`, `management` (REST/telemetry), `.frb` Java
serialization, log4j configuration.

## File mapping

`src/main/java/app/freerouting/<pkg>/<Name>.java` →
`src/freerouting/<pkg>/<Name>.hpp` (+ `<Name>.cpp` when there is non-trivial code).
Namespace mirrors the package: `app.freerouting.geometry.planar` →
`freerouting::geometry::planar`. Class and method names are kept as in Java
(camelCase) so the two code bases can be read side by side.

## Type mapping

| Java | C++ |
|---|---|
| `int`, `long` | `int32_t`, `int64_t` (compiled with `-fwrapv` to keep wrap-around) |
| `BigInteger` | `BigInt` = `boost::multiprecision::cpp_int` (see `java_compat.hpp`) |
| `BigInteger.mod` | `javaMod()` (result always ≥ 0) |
| `BigInteger.intValue()` | `bigToInt()` (low 32 bits, like Java) |
| `Math.round(double)` | `javaRound()` (floor(x + 0.5), not `std::round`) |
| `(int) double` | `javaDoubleToInt()` (saturating, NaN → 0) |
| `>>>` | shift on the unsigned type |
| immutable polymorphic value objects (`Point`, `Vector`, `Direction`, `Shape`, `Line`, …) | `std::shared_ptr<const T>`; aliases `PointPtr`, `VectorPtr`, … ; Java `null` → `nullptr` |
| `equals` / `hashCode` | `equals(const T&)` / `hashCode()` kept as methods |
| enum-like singleton classes (`Signum`, `Side`) | `enum class` + free functions |
| `Collection`/`List`/`LinkedList` | `std::vector` (or `std::list` where iterators must stay valid) |
| `Serializable` | dropped |
| `FRLogger` | `freerouting/logger/FRLogger.hpp` (stderr, levels) |
| `org.locationtech.jts` | Boost.Geometry |

Double dispatch: Java overloads such as `translateBy(IntVector)` /
`translateBy(RationalVector)` stay as virtual overloads; `return this` uses
`enable_shared_from_this`.

## Determinism

The router must stay deterministic (see `AGENTS.md`). Never iterate
`std::unordered_map`/`unordered_set` where Java iterates an ordered or
insertion-ordered collection; use `std::map` or a vector instead.

## Conventions adopted during the port

- **Covariant returns** (`Shape.offset` returning `TileShape`, etc.): the shape hierarchy uses
  virtual bases (`Area` → `Shape` → `ConvexShape`/`PolylineShape` → `TileShape` →
  `RegularTileShape` → `IntBox`/`IntOctagon`; `Simplex`, `Circle` final). Overrides return the
  base pointer type; `*Impl` methods carry the concrete type and `as<T>()` does
  `dynamic_pointer_cast`.
- **`return this` on objects that are not owned by a `shared_ptr`** (e.g. a stack instance calling
  `normalize()`): `weak_from_this().expired()` → return a copy instead.
- **Lazy caches** (Java fills fields on first use): `std::call_once`, filling the whole cache at
  once; caches of convex pieces (`PolygonShape`, `PolylineArea`) use a mutex and
  `std::optional<std::vector<...>>`.
- **Null conventions**: Java `null` array → empty vector or `std::optional`; Java `null` object →
  `nullptr`. Where Java would throw a `NullPointerException`, the port throws `std::logic_error`.
- **Sorting**: `Arrays.sort` / `Collections.sort` → `std::stable_sort` with `compareTo` (Java's
  object sort is stable).
- **Randomness**: `java.util.Random` → `JavaRandom` in `java_compat.hpp` (bit-exact;
  `Collections.shuffle` reproduced in the same loop order). Used with fixed seeds, as in Java.
- **BigInteger**: `cpp_int` with expression templates off (`et_off`); helpers `bigToIntExact`,
  `bigCompare`, `javaFloorMod`, `javaAbs`.
- **PlanarArea (JTS)** → Boost.Geometry `multi_polygon<point_xy<double>>` (clockwise, closed).
  Vertex order of results may differ from JTS; only used for zones, DRC and rendering.
- **`Comparable<Object>`** → `datastructures::ComparableObject`, a common virtual base of
  `ShapeTree::Storable` and `UndoableObjects::Storable` so a board item has one `compareTo`.
- **ShapeTree**: nodes owned by the tree (`shared_ptr`), parent links raw; leaves reference their
  object by non-owning pointer; `ReentrantReadWriteLock` reproduces Java's reentrant RW lock.
- **UndoableObjects**: `std::map` ordered by `compareTo`; undo/redo nodes live in an arena and are
  freed by a mark-and-sweep from the live roots (Java relies on the GC). Not thread-safe.
- **PlanarDelaunayTriangulation**: corners/edges/triangles in arenas with raw links; edge ids and
  the unused edges created in `splitAtInnerPoint` are kept, because they determine result order.

## Known divergences

- Some Java paths that crash with `NullPointerException` throw or return empty here.
- Java bugs that affect results are kept on purpose (marked with a comment "Java bug kept").

## Board package decisions

- **GUI-only parts deferred**: `printInfo` / `ItemInfoPrinter`, `TextManager` texts, hover info and
  the `PrintableShape` conversions are ported together with the gtkmm GUI.
- **Ownership of board items**: items are `std::shared_ptr<Item>` held by `UndoableObjects` (and by
  undo nodes). Sets of items are `std::set<Item*, ItemCompare>` ordered by `Item::compareTo`
  (descending id, as Java's `TreeSet<Item>`). Removed items are kept alive in a board "graveyard"
  so that raw `Item*` held by other structures (autoroute info, caches) stay valid, as with Java's
  GC; the graveyard is purged only at safe points.
- **Board snapshots** (`BasicBoard.serialize/deserialize/clone/getHash`): the autorouter uses them
  heavily (fallback runner, board history, strict DRC rollback). The C++ port replaces Java
  serialization with an explicit deep copy of the board and a deterministic content hash; the
  `.frb` file format itself is still not ported.
- **Library/rules objects**: `Padstack`, `Package`, `LogicalPart`, `Net` are owned by their lists
  (`unique_ptr`) and referenced by raw pointer; `ViaInfo`, `ViaRule`, `NetClass` are `shared_ptr`
  (they can be removed while referenced); removed net classes are kept alive.
- **Deferred implementations** (declared, implemented once the board exists):
  `BoardRules::changeClearanceClassIndex/removeClearanceClass`, `BoardLibrary::isUsed`.
  The `Net` board queries live in `rules/NetBoardQueries.cpp`.
- `Nets` keeps a pointer to the owning `BoardRules` (Java goes through `getBoard().rules`).
- `board.state.Communication.coordinateTransform` is the `io::CoordinateTransform` (DSN scale).
- **Item sets**: `ItemSet = std::set<Item*, ComparableLess>` and
  `searchtree::ObjectSet = std::set<SearchTreeObject*, ComparableLess>`, i.e. ordered by
  `compareTo` like Java's `TreeSet`. Never key an ordered container on raw pointer values where
  Java iterates it (pointer order is not deterministic); a `std::map<const Item*, ...>` is only
  used for lookups (Java `IdentityHashMap`/`HashMap` with identity keys).
- **Item lifetime**: items are created with `std::make_shared` and inserted through
  `BasicBoard::insertItem`. `removeItem` "buries" the item in the board graveyard;
  `BasicBoard::clearGraveyard()` frees the buried items no longer referenced by the undo history
  (`use_count() == 1`). Nothing calls it yet: it must only run at points where no algorithm
  holds raw `Item*` to removed items (to be wired at the end of an autoroute pass).
- **Retired search trees**: `SearchTreeManager` moves dropped compensated trees to
  `retiredTrees_` instead of destroying them, because items key their per-tree data by tree
  address and may still hold entries for them.
- **`instanceof RoutingBoard`**: replaced by virtual hooks on `BasicBoard`:
  `asRoutingBoard()` (nullptr on a plain board), `normalizeClipShape(layer)` (the changed area of
  a RoutingBoard) and `joinChangedArea(point, layer)` (no-op on a plain board).
- **HashMap iteration**: `BasicBoard.normalizeAllTraces` iterates a `HashMap<Integer, …>` of nets
  in Java; the port uses `std::map` (ascending net number, which is also Java's iteration order
  for small non-negative `Integer` keys). Same for the fracture island maps.
- **Board hash**: `BasicBoard.getHash` (MD5 of the Java serialization) is replaced by an FNV-1a
  hash of the traces (id, layer, half width, nets, corners) and vias (id, nets, center). It is
  only compared with itself (board history / rollback), never with Java's value.
- **const and lazy caches**: Java fills transient caches from methods that are `const` in C++
  (`boundingBox`, `tileShapeCount`, `isTraceObstacle`, ...). These go through `const_cast` to the
  non-const lazy getter, or use `mutable` members; the cached values are deterministic.
- **Logger**: `FRLogger` is a class with static methods; in a `.cpp` use
  `using logger = freerouting::logger::FRLogger;` and call `logger::warn(...)`. Trace-level
  "net 49/94" debug logging of the Java code is kept only where it is a plain message.
- **Polyline line identity**: `PolylineTrace.change` compares `Line` objects by reference like
  Java; the port compares the `LinePtr` pointers, so algorithms that build a new polyline must
  reuse the unchanged `LinePtr`s (as Java reuses the `Line` objects).

## RoutingBoard and optimize package decisions

- `RoutingBoardOperations` and `RoutingBoardSearchFacade` are folded into `RoutingBoard`. Java's
  `undo`/`redo` overrides only delegate to the same logic as `BasicBoard`, so they are not
  overridden.
- Nullable parameters: Java `Collection<Item> ignoreItems` → `std::vector<Item*>*` (nullable;
  `DrillItemMover.check` appends to it as in Java). Java nullable `ShapeEntrySide`, `Direction`,
  `TimeLimit` and `Set<Pin>` → nullable pointers. Java `Boolean` → `std::optional<bool>`.
  `int[]` holders (`tiePadsOut`, `IntOctagon[] tidyRegionHolder`) → pointers.
- `IntOctagon.EMPTY` is compared by reference in `optChangedArea` (as in Java): pass
  `IntOctagon::EMPTY()` itself to skip the pull tight.
- Polylines returned unchanged are compared by `PolylinePtr` value (Java reference compare in
  `TraceShover.springOver`/`springOverObstacles`).
- `ShoveCheckCache`: `thread_local` instead of `ThreadLocal`; the owning board is identified by
  `RoutingBoard::instanceSerial()` instead of a `WeakReference`.
- `TraceTightener.avoidAcidTraps` returns its input: the Java body after `if (true) return` is dead.
- Java iterates `HashMap<Integer, …>` in `connectNetlessPads` and `clusterNetTies`, and the order
  is visible (cluster ids). `javaHashMapKeyOrder` in `RoutingBoard.cpp` reproduces Java's bucket
  order (capacity growth and `h ^ (h >>> 16)` spreading; tree bins are not modelled).
- The "net 94" debug traces of `insertForcedTracePolyline` are dropped; the other trace messages
  are kept and only built when trace logging is on.

## io/specctra package decisions

- Entry points: `io::specctra::DsnReader::readBoard` (DSN → `RoutingBoard`) and
  `io::specctra::SesWriter::write` (board → SES). The Java `DsnReader` result type is
  `io::BoardReadResult` (`Kind` SUCCESS / OUTLINE_MISSING / PARSE_ERROR / IO_ERROR + warnings).
  The board is created as a `unique_ptr` inside `BoardHandling` and handed over to the result with
  `releaseBoard()` (`shared_ptr`).
- `DsnReadOptions::canonicalPlacementOrder` (default `true`) keeps the Java component order
  (stable sort by name) so that item ids are deterministic.
- SES numbers are exact: `SesNumbers` uses `boost::multiprecision` rationals (`Rational`) and a
  `Decimal` (BigInteger unscaled value + scale) that replaces `BigDecimal`, with HALF_EVEN rounding
  as in Java. Java `IOException`s on unencodable coordinates → `SesNumberError`.
- Only the reading half of the parser scopes is ported. The DSN `writeScope` methods (writing a
  `.dsn` back) are deferred, except `Resolution` and `Parser`, which SES writing needs. `SesReader`
  and `RulesReader`/`RulesWriter` are not ported yet.
- `PolygonWireScan::netsByLayer` returns an empty list on any exception (as Java does).
- `parser::boardToDsn`/`boardToDsnRel` (free functions in `BoardShapeToDsn`) replace
  `CoordinateTransform.board_to_dsn(Shape, Layer)`, so `io::CoordinateTransform` does not depend on
  the parser shapes.
- The debug build reads boards slowly (tutorial board ≈ 3.5 s, Issue029 ≈ 6 s); the test reading
  every fixture runs only when `FREEROUTING_ALL_FIXTURES` is set.

## autoroute package decisions (maze search core)

- Ported: `expansion`, `drill`, `maze` (AutorouteControl, AutorouteEngine, MazeSearchEngine with
  MazeExpansionEngine / MazeRipupResolver / MazeTraceShover, DestinationDistance), `path`
  (Connection, FoundConnectionLocator with the 45 degree and any angle variants,
  FoundConnectionInserter, PlannedConnection) and the `RoutingBoard` autoroute members
  (`RoutingBoardAutoroute.cpp`).
- **Memory**: expansion rooms, doors and drills are `shared_ptr` and are tracked in the thread local
  `expansion::ExpansionArena`. Rooms and doors reference each other (Java GC cycles);
  `ExpansionArena::collect()` marks from the roots registered by `AutorouteEngine` (incomplete and
  complete rooms, drill pages, item autoroute infos, via drill infos) and breaks the cycles of the
  unreachable objects. `AutorouteEngine::clear()` ends with `collect()`.
- **Collections**: the maze expansion list (Java `TreeSet` with a consistent total order) is a
  `std::set`; its overridden `add` (fanout escape window filter) is
  `MazeSearchEngine::addToExpansionList`. The room neighbour comparators of
  `SortedRoomNeighbours` and its 45 degree / orthogonal variants are not transitive, so they use
  `JavaTreeSet`, which reproduces the insertion path of `java.util.TreeMap` exactly.
- **Reference comparisons**: Java compares `FloatPoint` references in
  `FoundConnectionLocator.calculateNextTrace`; the only corner a subclass returns that can be the
  same object is the current from point, which the C++ subclasses mark with
  `NextCorner::isCurrentFromPoint` (`adjustStartCorner` returns `nullopt` for "unchanged"). The
  `Point` references returned by the forced trace insertion are compared as `shared_ptr` identity
  in `FoundConnectionInserter` (the board returns the same corner objects as Java). In
  `MazeTraceShover.segmentProjection` the reference compare is replaced by value equality (the
  compared points are copies there).
- `AutorouteEngine::autorouteConnection` takes `RipupCosts*` (mutable: the locator backtrack
  records the rip-up costs as Java `ripupCosts.put` does).
- Dropped debug traces (logging only): ROOM_EDGE_REMOVE, COMPLETE_ROOM, ROOM_DOOR, RAW_SECTION,
  CHECK_RIPUP, BACKTRACK_*, compare_trace_* and first_room_mismatch_detail; the U27 fanout
  diagnostics of `FoundConnectionInserter` are a no-op without trace logging and are dropped too.
- `RoutingBoard::fanout` sorts the unconnected items starting from the id order of the `ItemSet`
  (Java starts from the iteration order of the returned set) with a stable sort as Java's
  `List.sort`.

## autoroute pipeline, settings and CLI decisions

- **Board copies**: `RoutingBoard::deepCopy()` copies the board with its clearance baseline;
  `deserializedCopy()` reproduces the Java `serialize` / `deserialize` round trip (no baseline, no
  routing ledger seed) and replaces the `byte[]` input board of the routing fallback strategies.
  Items removed from the board may be freed, so code that keeps an item past its removal (as Java
  does with references) holds `shared_from_this()`.
- **BatchOptimizer**: the candidates of a pass run one after the other in the FIFO order Java
  consumes its thread pool results, each on its own deep copy, which gives the same result. The
  PRIORITIZED item selection strategy and the candidate task factory (tests only) are not ported.
- **ClearanceBaseline**: the item type key is the `typeid` name of the item class (Java uses the
  class name); only equality matters.
- **Hash ordered collections**: `javaHashMapOrder` reproduces the iteration order of a Java
  `HashMap` with the record hash `31 * h + component`. `ExitStubs.snapNearJoints` iterates an
  identity hashed `HashSet` in Java (arbitrary order); the port uses the id order of the `ItemSet`.
- **RouterSettings**: property change listeners (GUI binding) are not ported. `applyNewValuesFrom`
  reproduces `ReflectionUtil.copyFields` field by field, including its quirk that enum fields
  (scoring versions, optimizer patience) are never copied from a higher priority source.
- **SettingsMerger / sources**: `DefaultSettingsSource`, `DsnFileSettings` and `CliSettings` are
  ported. `ReflectionUtil.setFieldValue` (CLI `--router.<path>=<value>`) is a table of the fields
  with their `@SerializedName`; array paths through `layers` and `-is` (item selection) are not
  supported. API, GUI, KiCad project, rules file and environment sources are not ported.
- **BoardSettingsApplier**: `RoutingJob.drcSettings` does not exist, so the clearance tolerance
  only updates the board rules.
- **RoutingJob** is partial: no ids, queues, file handling, JSON or KiCad project; the job timeout
  string is not converted into `timeoutAt` by the CLI yet.
- **CLI** (`apps/freerouting_cli.cpp`, target `freerouting_cli`): `-de <dsn> -do <ses>` plus the
  `CliSettings` arguments and `-ll <level>`. The board is prepared as
  `HeadlessRoutingSession.Builder.prepare()` does for a DSN design (settings merge, layer count,
  board specific optimizations, net class exclusions, `BoardSettingsApplier`, connectivity
  preparation, initial clearance baseline), then `RoutingPipeline` runs and `SesWriter` writes the
  session with the design file name, as `FreeroutingHeadlessEngine` does.
- Metrics Java reads from the JVM (allocated bytes, peak heap) are reported as N/A / -1.

## Performance changes (port only, same results)

Each change keeps the Java results (checked with the Issue034 batch hash and a byte identical
CLI session file); none of them exists in Java.

- `BoardOutline`: `shapeGap` is memoized per pad shape and `isEdgePin` per pin (keyed by its
  center and shape objects); the memos keep the shapes alive and are cleared when the outline
  geometry changes. `computeEdgeWindows` runs after every undo (`invalidateEdgePinNetCache`).
- `ShapeTree::TreeNode` keeps `isLeaf` and the bounds as `IntOctagon*` (`boundingOctagon`, kept in
  sync by `setBoundingShape`, the only way to change the bounds). `MinAreaTree` searches and
  `ShapeSearchTree45Degree::completeShape` intersect octagons directly instead of a dynamic_cast
  and a double dispatch per node; `positionLocate` computes the union areas on stack octagons and
  replaces a node's bounds only when the union differs.
- `UndoableObjects::ReadIterator` keeps the map position and only searches again from the last
  key after a map erasure.
- `Simplex::removeRedundantLines` uses raw pointers to the lines it owns (no atomic reference
  count traffic).
- Board deep copy (`BasicBoard` copy constructor): the copied traces, drill items and an up to date
  outline adopt the default tree shapes of their source items instead of calculating them again.
  `FREEROUTING_VERIFY_COPY_SHAPES=1` recalculates them and logs any difference.
- `fastCast<T>(p)` (`FastCast.hpp`) replaces `dynamic_cast<T*>(p)` for `SearchTreeObject`, `Item`,
  `CompleteFreeSpaceExpansionRoom`, `TileShape`, `IntOctagon`, `IntBox` and `Simplex`: the root
  classes (`ComparableObject`, `ExpansionRoom`, `Area`) have virtual type queries (`asItem()`, ...)
  that return the same pointer. These classes use virtual inheritance, where `dynamic_cast` walks
  the hierarchy comparing type names with `strcmp`; in the maze search it took about 30% of the
  autorouter time (Java `instanceof` is nearly free). Search tree nodes use `isLeaf` instead of
  `dynamic_cast<Leaf*>`.
- The lazily computed geometry caches (`Line` direction, `Polyline`/`Simplex` corners, bounding
  shapes) use `datastructures::OnceFlag` instead of `std::once_flag`: same once-only semantics
  without an operating system object (with MinGW every `std::once_flag` creates and closes a
  kernel event on first use).
- `OctagonBounds` (`OctagonBounds.hpp`): the 8 border values of an `IntOctagon` as a plain value
  with inline `intersects` / `overlaps` (the Java comparisons). `TreeNode::octagonBounds` copies
  them next to the node, so the `MinAreaTree` search and the 45 degree `completeShape` do not
  follow a pointer per node; `completeShape` refreshes the query bounds whenever it shrinks its
  bounding shape. `IntOctagon`/`IntBox` intersection compares the box bounds directly instead of
  allocating `toIntOctagon()`. Each `InnerNode` also keeps copies of its children's bounds
  (`setFirstChild` / `setSecondChild` and `setBoundingShape` keep them in sync): the searches test
  a child on the parent's copy and load the child node only if it has to be visited (the cache
  misses on the node loads were the largest cost of the maze search on Linux).
- `TreeNode::layerMask`: bit l set if a leaf of the subtree lies on layer l (leaf: the layer of its
  shape, `ShapeSearchTree::storedShapeLayer`; inner node: OR of the children, updated on insert and
  remove). There is one tree for all layers, so the searches for one layer (the 45 degree
  `completeShape` and the `ShapeSearchTree` overlap searches) skip the subtrees without that
  layer. Their leaves would fail the layer test, which comes first and has no side effects, so the
  results are the same. Layers >= 64 or unknown use all bits.
- `fastCast` also covers the expansion rooms (`CompleteExpansionRoom`, `FreeSpaceExpansionRoom`,
  `IncompleteFreeSpaceExpansionRoom`, `ObstacleExpansionRoom`) and the expandable objects
  (`ExpansionDoor`, `TargetItemExpansionDoor`, `ExpansionDrill`, `DrillPage`).
- Fewer `shared_ptr` copies in hot loops: `completeNeighbourRooms` scans the doors by raw pointer
  (a door is copied only while an obstacle room's doors are recalculated), and the 45 degree
  `completeShape` / `restrainShape` use the room octagons by reference (`shapeRef()`).
- Tried and dropped: LTO (`-flto`) does not link with MinGW (`.gnu.linkonce` thunk conflicts).

## GUI port

The GUI (`gui/*` Swing, gtkmm 4 in the port) starts with the board drawing, which the MCP debug view
(`freerouting_mcp --debug-view`, see the README) uses headless:

- `gui/rendering/BoardPalette`: the default colors of `ItemColorTableModel` (per layer, the inner
  signal layers cycling through 6 trace colors, the power layers black), `OtherColorTableModel` and
  `ColorIntensityTable`. The Swing table models (editing, saving, locale) are not ported.
- `debugview/BoardSnapshot`: the items to draw as plain millimetre geometry, taken from the board
  (outline, traces, vias, pins per layer, obstacle and conduction areas, component positions), plus
  the ratsnest (`DesignRulesChecker.getAllAirlines`) and the clearance violations
  (`getAllClearanceViolations`). Taking it only reads the board: the board hash does not change and
  the routing results stay the same (checked on Issue034 with publishing always on: same SES).
- `debugview/SnapshotRenderer` and `debugview/Raster`: draw the layers bottom up with the top layer
  in front, as `BoardRenderer` does with the default layer order. Planes are filled at their
  intensity, keepouts are drawn as outlines, and incompletes and violations go on top. The PNG
  needs no library: it is an indexed image with no antialiasing, compressed with a fixed Huffman
  deflate. The SVG holds the same geometry.

Not ported yet: `GraphicsContext` with the screen transform, zoom and the active layer,
`ItemDrawInfo` highlighting, `NetIncompletesGraphics` length violation markers, interactive
selection and editing, and the board frame and menus.

## Temporary stubs

To be replaced when the corresponding package is ported:

- `autoroute/plane/FastPlaneConnectivityGridStub.cpp`: every conduction area is one unfractured
  island (no grid rasterization yet).
- `optimize.ViaNudger` (off by default) is not ported yet: with
  `optimizer.via_nudge_enabled` the optimizer logs a warning and skips the step.
- `ConductionArea.fractureMemoForCopy` / `adoptFractureMemo` are not ported (they need the real
  `FractureMemo`); `ConductionArea.getDetailedFillArea()` returns the empty area where Java would
  return `null` (area not filled, nothing cached).
