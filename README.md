# freerouting-cpp

C++20 port of [Freerouting](https://github.com/freerouting/freerouting), the autorouter for
printed circuit boards. It reads Specctra designs (`.dsn`), routes and optimizes them and writes
Specctra sessions (`.ses`), the files KiCad and other EDA tools export and import.

The port follows the Java code class by class and keeps its semantics, so for the same design and
settings it produces the same routing. See [PORTING.md](PORTING.md) for the design decisions and
what is not ported yet.

## Status

- Router core, autorouter, optimizer, DSN reader and SES writer: ported.
- `freerouting_cli`: command line router.
- `freerouting_mcp`: Model Context Protocol server (stdio) for AI assistants.
- `freerouting_gui`: gtkmm 4 front end — placeholder, the Java GUI is not ported yet.

## Building

Requirements: a C++20 compiler (GCC or Clang), CMake >= 3.20, Boost >= 1.80 (headers only) and,
for the GUI, gtkmm-4.0 >= 4.10.

```sh
./configure --prefix=/usr [--enable-gui] [--enable-tests]
make
make check        # with --enable-tests
make install      # DESTDIR is honoured
```

`./configure --help` lists every option. CMake can also be used directly:

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DFREEROUTING_BUILD_GUI=ON
cmake --build build
```

On Gentoo the package is in the [gentoo-mcp-lab](https://github.com/gcampagnoli/gentoo-mcp-lab)
overlay as `sci-electronics/freerouting-cpp`. The default build is headless (CLI only, no X or
Wayland dependencies); USE `gui` adds the gtkmm 4 front end.

## Usage

```sh
freerouting_cli -de board.dsn -do board.ses
freerouting_cli -de board.dsn -do board.ses --router.autorouter.max_passes=20 -ll warn
```

## Zoned routing (experimental)

`--router.autorouter.zoned=true` routes dense areas of the board in parallel before the rest. This
is not part of Freerouting: the results differ from the Java router, and the default routing is
not affected. `freerouting_cli -de board.dsn -study -` prints the zone analysis without routing.

### Zone search

1. **Connections.** The open connections are the rats nest airlines of every net that is routed and
   is not a plane. Each one is a segment between two pins.
2. **Density field.** Each connection adds a normalized two-dimensional Gaussian to a density field.
   - The Gaussian is centred on the midpoint of the airline, the centre of the circle that has the
     airline as diameter.
   - Its standard deviation is the circle radius, half the airline length, and never less than one
     routing pitch (the default trace width plus the clearance).
   - The amplitude is `1 / (2π σ²)`, so every connection weighs the same. A short connection piles
     its weight on a small spot; a long one spreads it thinly over a wide area.

   Where many short connections are close together, the field has a hill. A backbone running across
   the board adds almost nothing anywhere.
3. **Grid.** The field is sampled on a grid.
   - Each cell is one pitch wide, or 1/512 of the extent of the pins if that is larger.
   - The grid extends six pitches beyond the pins.
   - Each Gaussian is cut at 3σ and computed as the product of an x and a y factor (it is
     separable), so a connection costs one pass over its square of cells.
4. **Hills by persistence** (ToMATo-style clustering).
   - The cells are visited from the highest density down. Equal densities are visited in cell
     order, so the result is deterministic.
   - A cell with no visited neighbour (8-neighbourhood) starts a new hill: it is a local maximum.
   - Otherwise the cell joins the neighbouring hill with the highest peak.
   - When a cell touches several hills, a lower hill merges into the highest one if its prominence
     is below `zoned_persistence` × the highest density of the board. The prominence is its peak
     minus the density of the saddle cell being visited.
   - Hills that stand out by more than that stay apart. Noise and small bumps are absorbed.
5. **Local connections and backbones.** Each pin end lies in the hill of its grid cell.
   - A connection whose two pins lie in the same hill is local to that zone.
   - Every other connection is a backbone.

   A zone needs at least `zoned_min_connections` local connections.
6. **Rectangles.**
   - A zone's area is the bounding box of the pins of its local connections, plus 2 mm on every
     side, clipped to the board.
   - Two zones whose rectangles overlap are cut apart by a line between their centres (the mean of
     their connection midpoints), across the axis where the centres lie further apart; the
     connections across the line become backbones. Only zones whose centres are within 4 mm are
     joined (union box). This repeats until no two rectangles overlap. (Joining every overlap made
     one rectangle of most of a dense board.)
   - The connections are then assigned again by rectangle. A connection is local if both pins lie
     inside the same rectangle. A pin of a backbone that lies inside a rectangle gets a stub there.
   - Zones left with fewer than `zoned_min_connections` local connections are dropped. The rest are
     numbered by the lower-left corner of their rectangle, by x and then by y.
   - With fewer than two zones there is nothing to run in parallel, and the board is routed as a
     whole.

Settings:

| Setting | Default | Meaning |
|---|---|---|
| `zoned_persistence` | 0.2 | Prominence, as a fraction of the highest density, a hill needs to stay a zone of its own. Lower values give more, smaller zones. |
| `zoned_min_connections` | 16 | Local connections a zone needs. |

### Routing

1. **Stub vias.** A backbone with one pin in a zone is cut at the zone border.
   - A fixed via (the stub) is placed on the border where the airline leaves the rectangle, in the
     direction of the other pin.
   - It is inset by the via radius plus twice the clearance.
   - If that spot breaks a clearance or touches a pin, nearby spots are tried: along the border,
     alternating sides, and at each one also up to two steps deeper into the zone.
2. **Parallel zones.** Each zone is routed by its own thread, largest work first, on a copy of the
   board. In the copy:
   - a keepout covers everything outside the rectangle;
   - the zone's items move to new nets;
   - every other net is ignored and its copper fixed;
   - copper outside the rectangle is removed (user fixed copper included); pins outside lose
     their nets, except the pins of plane nets.
3. **Merge.** The traces and vias of each zone are copied back with their original nets, in zone
   order. The result does not depend on the number of threads.
4. **Backbones.** The normal routing stage connects what is left, stub to stub. Afterwards, a stub
   via whose traces all arrive on one layer is removed, as long as the net stays connected.

## MCP server

`freerouting_mcp` lets AI assistants (Claude Desktop, Cursor, Cline) route boards through the
[Model Context Protocol](https://modelcontextprotocol.io). It is the C++ counterpart of the local
mode of the Java MCP server ([docs/API/MCP.md](https://github.com/freerouting/freerouting/blob/master/docs/API/MCP.md),
option B): JSON-RPC 2.0 over stdio, one message per line, everything local. Logs go to stderr.

```json
{
  "mcpServers": {
    "freerouting-cpp": { "command": "/usr/bin/freerouting_mcp", "args": ["-ll", "warn"] }
  }
}
```

The tools keep the Java names. Where Java bridges its REST API, the C++ server keeps sessions and
jobs in the process. REST style tools accept their arguments flat or nested under `path`, `query`
and `body` like the Java tools, and return `{status, contentType, body}`.

| Tool | |
|---|---|
| `autoroute_board` | One turn: `filePath` or `fileContent`, `outputFormats` (`SES`, `DRC_SUMMARY`), `timeoutSeconds`, `routerSettings`; `outputPath` (C++ only) writes the SES to a file instead of returning it. |
| `create_session`, `list_sessions`, `get_session_details` | Sessions. |
| `enqueue_job`, `list_jobs` | Jobs of a session. |
| `upload_job_input_from_local_file`, `upload_job_input_file` | Design of a job: a local path, or Base64 in `data`. |
| `update_job_settings`, `get_effective_settings` | Java names (`maxPasses`, `jobTimeoutString`, `optimizerSettings.enabled`, ...) or any router setting as a dotted path, e.g. `{"autorouter.zoned": true}`. |
| `list_router_settings` | C++ only: every router setting (112): path, CLI form, type, default and meaning; `filter`, `group`; with a design (`filePath`, `jobId`, `settings`) also the value that applies to it. |
| `start_job`, `cancel_job`, `get_job_details` | Routing runs in the background; poll every 2-5 s. `enqueue_job` and `start_job` also take `settings`. |
| `download_job_output_to_local_file`, `download_job_output_file` | Routed SES: to a local path, or Base64. |
| `get_job_drc_summary` | Clearance violations and unrouted connections. |
| `get_job_drc_report` | KiCad DRC JSON (clearance violations, unconnected items, dangling tracks and vias, in mm); `compact` for totals and samples. |
| `get_job_logs`, `get_session_logs` | Log entries; C++ only: `level` (lowest level, default INFO) and `limit` (last n). |
| `get_system_status`, `get_system_environment`, `encode_base64`, `decode_base64` | Utilities. |
| `get_board_zones` | C++ only: the zones of the zoned router, without routing. |
| `extract_zone_model`, `check_zone_placement` | C++ only: one zone to the CadMust-Neo placer and back (see below). |
| `route_zone_placement` | C++ only: routes a placed zone to measure how routable the placement is (see below). |
| `place_route_zone` | C++ only: places a zone part by part, routing after each part (see below). |
| `release_nets` | C++ only: DSN to DSN for a partial rip-up and reroute (see below). |
| `repair_ses` | C++ only: SES to SES, shrinks the drill of vias with a small annular ring and drops the dangling items of a KiCad DRC (see below). |
| `pair_route_ratio` | C++ only: pad to pad straight line against the route length of differential pairs (see below). |

`get_board_zones` takes `filePath`, `fileContent` or `jobId`, and optionally `persistence`,
`minConnections` (defaults: the job's `zoned_persistence` / `zoned_min_connections`, else 0.2 /
16) and `includeNets`. It returns an array of zones, in the order and numbering of the zoned
routing log, each with:

- its rectangle: `rectMm` in KiCad coordinates, plus `x0Mm`, `y0Mm`, `x1Mm`, `y1Mm`, `widthMm`,
  `heightMm` in DSN coordinates (y up, kept for compatibility);
- its centre: `centreMm` in KiCad coordinates, plus `centreXMm` / `centreYMm` in DSN coordinates;
- `localConnections` and `backbones`;
- the airline length;
- the number of nets, and with `includeNets` their names.

### Router settings on the fly (C++ only)

Every router setting can be given per call, on top of the defaults and the DSN:

- `settings` on the tools that read a design (`get_board_zones`, `extract_zone_model`,
  `check_zone_placement`, `place_route_zone`, `route_zone_placement`), and on `enqueue_job` and
  `start_job`;
- `routerSettings` on `autoroute_board`;
- `update_job_settings` before `start_job`.

The value is a dotted path or a nested object, e.g. `{"autorouter.max_passes": 30,
"autorouter.prefer_inner_planes": true}`. An unknown setting or a bad value is an error.
Settings directly below `router.` may be written without a dot, e.g. `{"job_timeout": "01:00:00"}`.
`list_router_settings` lists all of them, with type, default and meaning. With a design, it also
shows the value that applies to it. On the CLI the same paths are `--router.<path>=<value>`.

`--router.<path>=<value>` arguments of `freerouting_mcp` itself are the base of every job and
design tool: `defaults < DSN < server command line < job and call settings`. As on the CLI, a bad
server argument is logged as a warning and skipped, and deprecated paths such as `--router.enabled` are
mapped to their new path (`router.autorouter.enabled`).

The job timeout is enforced, as in the Java job scheduler: at the earlier of `timeoutSeconds` /
`jobTimeoutString` and `job_timeout`, the job becomes `TIMED_OUT`. Its fanout, autorouter and
optimizer stop at their next check and keep the board they have. The stop can take some seconds
after the deadline. `autoroute_board` keeps its default of 300 s.

### Revisions, answer envelope and coordinates (C++ only)

These additions let a coordinator agent keep track of the board state.

**Board revision.** `board_revision` is a hash of the design bytes (`dsn-<16 hex>`). Any change to
the file changes it. It is returned in these places:

- the answers of `get_board_zones`, `extract_zone_model` and `check_zone_placement`;
- `get_job_details` (input revision);
- the body of `get_job_drc_report` and `autoroute_board`.

**Stale revisions.** `get_board_zones`, `extract_zone_model`, `check_zone_placement` and
`autoroute_board` take `expectedRevision`. If the design changed, the call is rejected:

- the first three answer `status: STALE_REVISION`, with the current revision and the next action
  `reload`;
- `autoroute_board` answers 409.

**Answer envelope.** `get_board_zones`, `extract_zone_model` and `check_zone_placement` start their
answer with these fields:

- `status`: `OK`, `NEEDS_SPACE`, `NEEDS_ATTENTION` or `STALE_REVISION`;
- `board_revision`;
- `warnings`: not blocking;
- `violations`: blocking, for example collisions or a zone outside the board;
- `next_actions`: suggestions `{action, detail}`. They are options and are never applied.

The rest of the result follows at top level, with the same fields as before. The REST-style tools
keep their `{status, contentType, body}` form, where `status` is the HTTP code.

**Coordinates.** The new fields are in KiCad millimetres, with y pointing down. The fields kept for
compatibility stay in DSN coordinates (y up) and are labelled as such. `get_job_drc_report` takes
`kicadCoordinates: true` to report positions with KiCad's y; by default it keeps Java's DSN y.

### Zone placement with CadMust-Neo

Two C++-only tools hand one zone to the
[CadMust-Neo](https://github.com/gcampagnoli/cadMust-neo-cpp) placer and check the result. Both work
in KiCad coordinates: nanometres in the model and mm in the results, with y pointing down. The DSN y
is negated. On the back side the KiCad orientation is the DSN rotation + 180°, as in KiCad's Specctra
import.

| Tool | What it does |
|---|---|
| `extract_zone_model` | Writes a zone as a `cadmust-model/1` model. |
| `check_zone_placement` | Compares the placed model with the design. Changes nothing. |

**`extract_zone_model`** takes `zoneId`, the same `persistence` and `minConnections` as
`get_board_zones`, `fill` (default 0.5) and `outputPath`. Without `outputPath` it returns the model
inline.

- **Members:** the components whose origin lies in the zone rectangle. Each body is its closed image
  outline (the courtyard) plus its pads.
- **Outline:** the zone rectangle, grown about its centre until the footprints cover at most `fill`
  of it, so the placer can move them and not only swap or turn them.
- **Edge pads:** every remote end of a connection leaving the zone becomes a locked one-pad
  footprint `FR_EDGE_<n>` with its net. It sits on the outline where the ray from the zone centre
  to the remote end leaves it, so the placer pulls the components the right way.
- **Nets:** plane nets are excluded.
- **Orientations:** `allowedAngles` (for example `[0, 180]`) limits the orientations of every
  moveable footprint. `allowedAnglesByReference` (for example `{"U3": [0, 90]}`) does the same per
  reference and wins over `allowedAngles`. The limits are written as `allowed_angles_deg`, a key
  only the C++ CadMust-Neo reads. Its rotation moves stay within the set. A footprint that starts
  outside its set gets a warning.

- **Escape room:** `routingHalo` (default 0) gives each footprint a ring of free space, so the
  placer does not pack parts so tight that the tracks and vias have no room. The ring is
  `routingHalo` × (track width + clearance) × the signal pads of the footprint's busiest side ÷ the
  signal layers. The rules are the board's defaults. Each pad counts for the side of the body
  nearest to it. The ring is written as the footprint's CadMust `clearance`, on its own side for SMD
  parts. The rules also go into the model as `routing`.

Run `optimize_placement` of CadMust-Neo on the model. With the C++ CadMust-Neo,
`crossing_weight_mm` (for example 3) adds a cost per crossing between the connection trees of two
nets. The trees are the minimum spanning trees of the pads, edge pads included. On cm4 zone 7,
`crossing_weight_mm` 3 cut the crossings from 53 to 19, for 2.6% more HPWL.

**`check_zone_placement`** takes the design (`filePath`, `fileContent` or `jobId`) and the placed
model (`modelPath` or `model`). It returns:

- **`placements`:** the new placement of every component: KiCad mm, angle, side, offset and turn.
- **`croppedArea`:** the area the placed footprints really take.
- **`areaGrowth`:** how far that area grows past the area the same footprints took before, per side.
- **`boardGrowth`:** how far it grows past the board outline, per side.
- **`collisions`:** the components outside the zone it collides with, on the same side or through
  hole.

The coordinator decides whether to move the neighbours or enlarge the board.

**`route_zone_placement`** judges a placement by routing it. It takes the design and the placed
model (`modelPath` or `model`) and does the following:

1. Applies the model to the design: the `(place ...)` entries of its footprints get the new
   position, side and rotation in the DSN's placement unit. `FR_EDGE_` pads are skipped.
2. Routes the rectangle of the model outline as one zone of the zoned router, on a copy:
   - connections with both ends inside are local;
   - connections leaving the rectangle end at stub vias on its border;
   - the copper outside goes, and a keepout closes the border.
3. With `compareOriginal` (default true), routes the same rectangle with the original placement.

Options:

- `ripUp` (default true) first removes the traces and vias of the nets with a pin in the zone, so
  both placements are routed from scratch.
- `timeoutSeconds` is the budget of each run (default 300).
- `outputDsnPath` saves the design with the placements applied.

For each run it reports open connections before and after, completion, traces, vias, trace length
and times. `comparison` gives the placed run minus the original. `status` is `OK` only when nothing
is left unrouted. With the model unchanged, both runs give the same result.
`open` lists the connections left open (at most 200): net, the two ends (`REF-pin`, `stub`, `via`
or `trace`), their KiCad coordinates in mm, and the airline length.

**`place_route_zone`** builds a zone placement piece by piece and routes it as it goes. It works on
the same rectangle as `extract_zone_model` (`zoneId`, `fill`):

1. The moveable parts of the rectangle are lifted off the board, and their pins lose their nets.
   Connectors (references J, P, CN, X, CON, USB) stay where they are unless `keepConnectors` is
   false.
2. The part with the most signal pins (the anchor) stays at its place. It is turned by 0, 90, 180
   or 270 degrees, whichever brings its pins nearest the fixed ends of their nets: stub vias on the
   border and pins of fixed parts.
3. The next part is the one with the most pins on nets that already have a placed end. Its
   candidate poses lie on a grid (`stepMm`, default 0.5) within `searchRadiusMm` (default 15) of
   the mean of those ends, in four turns. A pose is dropped when the body leaves the rectangle or
   comes nearer than `spacingMm` (default 2 x (track width + clearance)) to another body on the same
   side or a through-hole one. The poses with the shortest Manhattan distance from the pins to their
   ends come first.
4. The part goes to the first pose and its nets are routed (`passesPerPart` autorouter passes,
   default 3). The copper of the other nets stays fixed meanwhile; `focused` false routes the whole
   zone instead, which is several times slower. If that leaves more connections open than before
   the part, the next of `candidates` (default 3) poses is tried, and the best routing is kept.
5. A last routing of the whole zone (`finalPasses`, default the job's) takes what is still open.
6. Once `timeoutSeconds` (default 600) has passed, the remaining parts are placed without routing.

`priorityNets` lists the nets that must arrive, most important first: the order is a rank. Parts on
them are placed first, an earlier net sooner. A pose wins when it leaves fewer connections open on the
first net, then on the second, and so on, and then fewer open in all. Room for a via is kept around
their pins (`reserveMm`).

The zone has a memory (`rememberClosedNets`, default true): each priority net left with no open
connection is remembered for that design and zone, and in later runs it goes after the given
`priorityNets`, so a net that arrived once does not open again when the list changes. The server
keeps it, and for a `filePath` design also in `<filePath>.zone-memory.json`, so it outlives a restart.
`forgetClosedNets` clears it. The result gives `priorityNetsUsed` (the order used),
`rememberedNets`, `newlyRemembered` and `rememberedButOpen`. Nothing is remembered after a timeout.

The result gives the anchor, the order and pose of each part (KiCad mm and degrees), its tries and
the open connections after it, plus the final routing. `outputPath` writes the placed zone model,
which `route_zone_placement` can route again from scratch. `outputSesPath` writes a Specctra session
of the whole board, with the parts at their new places and the zone wiring as the placer routed it.
Before it routes, the tool removes the wiring of the zone's nets from the whole board, so the
session does not have it, including outside the zone. Stub vias are left out.

Results on four zones of one board, in connections left open (zone routing of the designer's
placement / placer / the placer's placement routed again from scratch):

| Zone | Connections | Original | Placer | From scratch | Placer time |
|---|---|---|---|---|---|
| 7 | 112 | 4 | 2 | 4 | 14 min |
| 19 | 116 | 2 | 3 | 6 | 19 min |
| 10 | 126 | 20 | 2 | 15 | 12 min |
| 4 | 158 | 8 | 15 | 22 | 39 min |

The incremental routing finds more than a routing from scratch, so keep the session when the
placement is used.

Logs: the lines of a job's own thread go to that job; lines of worker threads (zoned routing,
optimizer) go to every job running at that time.

Not ported: the HTTP, SSE and WebSocket transports, authentication, analytics, KiCad JSON inputs
and outputs (`upload_job_input_json`, `download_job_output_json`), `.rules` inputs, log streaming
and the zone island check of the DRC report.

### Board post-processing tools (C++ only)

Three tools that came out of closing the routing of a real board with KiCad's Python API. They work
on Specctra DSN / SES text and on the KiCad DRC JSON, never on a KiCad board file: locking the
tracks of a `.kicad_pcb` and refilling its zones stay with KiCad. Everything that the scripts had in
the code is an argument, with the old value as the default. Paths are on the machine of the server. The schemas list `filePath` (`sesPath` and `drcPath` for
`repair_ses`) as required, so that clients and models that take a schema literally always send it;
the server still accepts `fileContent` or `jobId` (`drcContent` for the DRC) in its place.

| Tool | What it does |
|---|---|
| `release_nets` | DSN to DSN, for a partial rip-up and reroute. |
| `repair_ses` | SES to SES, from the DRC JSON of the board the SES was imported into. |
| `pair_route_ratio` | Straight line against route length, for differential pairs. |

**`release_nets`** reads the design (`filePath`, `fileContent` or `jobId`) and writes `outputPath`.
The wires and vias of the nets whose name starts with one of `netPrefixes` (an array, or one comma
separated string) and is not in `excludeNets` get `releasedType` (default `route`: the router may rip
them up). Everything else gets `lockedType` (default `fix`), unless `lockOthers` is false. Items that
are also in the wiring of the protected design (`protectedFilePath` or `protectedFileContent`, e.g. the
hand routed original) stay locked: they match by net, layer and endpoints, rounded to
`keyRoundingUm` (default 20). `layerTypes` sets the type of structure layers, e.g.
`{"GND_PLANE1": "power"}`. `releasedItemsPath` writes the released items as JSON, in KiCad mm (y down),
so that the `.kicad_pcb` the SES goes back into can be locked to match. The answer has the counts,
the `topNets` (default 12) nets with most released items, the layers changed or not found, the
`input_revision` and the `board_revision` of the new DSN.

**`repair_ses`** reads the SES (`sesPath`, or the routed output of `jobId`) and the DRC JSON of the
board it was imported into (`drcPath` or `drcContent`, from `kicad-cli pcb drc --format json`), and
writes `outputPath`. For each via of the `annularTypes` violations (default `annular_width`) the drill
becomes diameter minus `drillDeltaMm` (default 0.30), not below `minDrillMm` (default 0.2). In a SES
the drill is part of the padstack name `<prefix>_<diameter>:<drill>_um`, so the via gets the new name,
and the padstack is added to the library when it is missing (`addPadstacks`). KiCad's SES import
honours that drill for any value except the one of the board's default via: a padstack named
`Via[0-3]_600:300_um` gets the drill of the net class (0.4 on a power net). A via that the DRC still
flags although its padstack already has the wanted drill is therefore given `substitutedDrillStepUm`
less (default 1 um: 0.299 mm); 0 leaves it alone. Wires with a `(type ...)` in `ignoredWireTypes`
(default `protect`, `fix`: the locked tracks the router sends back, which KiCad does not import) are
never touched. The track segments of
`trackDanglingTypes` (default `track_dangling`) and the vias of `viaDanglingTypes` (default
`via_dangling`) are removed; a wire that loses a middle segment is split in two. An item is found by
net and position within `matchToleranceMm` (default 0.05); a track segment also by the length at the
end of its DRC description, within `lengthToleranceMm` (default 0.01, negative to ignore it), because the
DRC position can be either end. The answer lists what was not found, what was ambiguous (left in
place) and what could not be fixed. Removing a dangling segment can leave the next one dangling:
run the DRC and the tool again.

**`pair_route_ratio`** reads a design and, for each pair `{name, padsP: ["REF.PIN", "REF.PIN"], padsN:
[...], lengthP?, lengthN?}`, gives the straight line between the pad centres of P and of N, and with
the route lengths you measured (mm) the ratio route / straight (a straight line shorter than
`minDistanceMm`, default 0.1, counts as that) and the skew. `padSeparator` (default `.`) splits the
reference from the pin; `table` returns a text table, with the name column `nameWidth` wide (default
22) and `netTailChars` characters of each net name (default all). A pad that is not in the design is
reported in `missingPads`, not as an error.

### Graphical debug view (C++ only)

A second MCP connection to the same executable shows the routing as images: the whole board or a
zone, with the connections, the open ones, the pass and the DRC clearance violations.

```json
{
  "mcpServers": {
    "freerouting-cpp": { "command": "/usr/bin/freerouting_mcp", "args": ["-ll", "warn"] },
    "freerouting-debug": { "command": "/usr/bin/freerouting_mcp", "args": ["--debug-view"] }
  }
}
```

While the debug view is connected, the routing server writes board snapshots to the debug
directory, `<temp>/freerouting-debug` by default. Both servers must see the same directory: they must
run on the same machine and as the same user, or both get `--debug-dir <dir>`. The view keeps
`viewers/<pid>.alive` fresh, and the routing server publishes only while that file is recent. With
`--debug-publish always` the routing server always publishes, and with `--debug-publish off` it never
does.

A snapshot is the board drawing (outline, traces, vias, pins, areas, components), the ratsnest of the
open connections, the clearance violations and the counts. Snapshots are taken in the routing thread
between passes and only read the board, so the routing results do not change. Each channel publishes
at most once every 3 s, and publishing takes at most about 10% of the time.

Channels:

| Channel | What it shows |
|---|---|
| `job-<id>-<design>` | A job of `autoroute_board` or `start_job`: at the start, during fanout, after every routing pass and at the end. |
| `job-<id>-<design>/zone<N>` | Zone N of a job routed with `autorouter.zoned`: the zone's own copy, pass by pass. |
| `<tool>-<design>-zone<N>` | `place_route_zone` (after every part placed, and the routing after it) and `route_zone_placement`. |

Tools of the debug view:

| Tool | |
|---|---|
| `list_views` | The channels, most recent first: stage, pass, connections, unrouted, DRC violations, time since the last update. |
| `show_view` | PNG of a channel (`channel`, or a part of its name; `latest` by default). `zoneId` on a zoned job shows that zone's own routing; with `fromBoard` it shows the board cut to the zone. Also: `layers` (names or indices), `window` `{x0, y0, x1, y1}` in mm (DSN coordinates, y up, like `x0Mm` of `get_board_zones`), `widthPx`, `ratsnest`, `violations`, `componentNames`, `format` (`png`, `svg`, `both`), `saveTo`. On the image, each zone rectangle carries `U open/connections V violations P pass`. The text lists the counts, the zones, the violations and the nets with the most open connections. |
| `view_history` | The counts of a channel, one row per publication (pass by pass). |
| `wait_for_view` | Waits for the next publication of a channel, also one that does not exist yet. |
| `clear_views` | Removes old channels. |

The colors are the defaults of the Java GUI (`ItemColorTableModel`, `OtherColorTableModel`):
`src/freerouting/gui/rendering/BoardPalette` is the first piece of the GUI port. The images are
drawn without any image library, with a small rasterizer and PNG encoder in
`src/freerouting/debugview`.

## Tests

`tests/data` holds the designs the unit tests use, taken from the Freerouting repository
(`fixtures/`, `examples/`). To run the opt-in test that reads every Freerouting fixture, configure
with `-DFREEROUTING_REPO_ROOT=/path/to/freerouting` and set `FREEROUTING_ALL_FIXTURES=1`.

## License

GPL-3.0, like Freerouting. See [LICENSE](LICENSE).
