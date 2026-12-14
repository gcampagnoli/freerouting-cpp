#pragma once
// Board post-processing tools of freerouting_mcp (C++ only), ported from three helper scripts that
// were written against KiCad's pcbnew Python API while closing the routing of a real board:
//
//   release_nets     (exp_part.py)  DSN -> DSN: lets the router rip up the wiring of the chosen nets
//                                   and keeps everything else, and the protected items, fixed.
//   pair_route_ratio (pairs5.py)    Pad to pad straight line against the measured route length of
//                                   differential pairs.
//   repair_ses       (fx.py)        SES -> SES: shrinks the drill of vias whose annular ring is too
//                                   small and drops the wires and vias that a KiCad DRC reports as
//                                   dangling.
//
// Everything the scripts had written into the code (rounding of the geometric key, the types of the
// wires, the drill difference, the tolerances, the layers, the pairs) is an option here.
// The tools work on Specctra DSN / SES text and on the KiCad DRC JSON. They never touch a KiCad
// board file: locking the tracks of a .kicad_pcb and refilling its zones stay with KiCad.

#include "freerouting/mcp/Json.hpp"

#include <array>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace freerouting::board::facade {
class RoutingBoard;
}

namespace freerouting::mcp {

// ---- release_nets ----------------------------------------------------------------------------

struct ReleaseNetsOptions {
  /// Nets whose name starts with one of these are released (required, at least one).
  std::vector<std::string> netPrefixes;
  /// Nets that are never released even when a prefix matches (exact names).
  std::vector<std::string> excludeNets;
  /// (type ...) given to the wires and vias that may be ripped up.
  std::string releasedType = "route";
  /// (type ...) given to all the other wires and vias (only when lockOthers).
  std::string lockedType = "fix";
  /// Give lockedType to everything that is not released. False leaves those items as they are.
  bool lockOthers = true;
  /// Quantum of the geometric key that decides which wires are the protected ones, in um.
  double keyRoundingUm = 20.0;
  /// New (type ...) of structure layers by name, e.g. {"GND_PLANE1": "power"}.
  std::map<std::string, std::string> layerTypes;
  /// How many of the most released nets are listed in the report.
  int topNets = 12;
};

struct ReleaseNetsResult {
  std::string dsn;       // the design with the new types
  Json report;           // counts, top nets, layer changes
  Json releasedItems;    // array of {kind, net, layer, x1Mm, y1Mm, x2Mm, y2Mm}, KiCad mm (y down)
};

/// protectedDsn: a design whose wiring is protected (its wires and vias are never released); nullopt for none.
ReleaseNetsResult releaseNets(const std::string& dsn, const std::optional<std::string>& protectedDsn,
                              const ReleaseNetsOptions& options);

// ---- pair_route_ratio ------------------------------------------------------------------------

struct PairSpec {
  std::string name;
  std::array<std::string, 2> padsP;  // "REF.PIN" at both ends of the P route
  std::array<std::string, 2> padsN;
  std::optional<double> lengthP;     // measured route length in mm, if known
  std::optional<double> lengthN;
};

struct PairRatioOptions {
  /// A straight line shorter than this is taken as this long when the ratio is computed, in mm.
  double minDistanceMm = 0.1;
  /// Separates the reference from the pin number in a pad name ("J23.9"); the last one counts.
  std::string padSeparator = ".";
  /// Keep only the last n characters of the net names in the table (0: all).
  int netTailChars = 0;
  /// Also return a text table, with the name column this wide.
  bool table = false;
  int nameWidth = 22;
};

Json pairRouteRatio(board::facade::RoutingBoard& board, const std::vector<PairSpec>& pairs,
                    const PairRatioOptions& options);

// ---- repair_ses ------------------------------------------------------------------------------

struct RepairSesOptions {
  /// New drill = via diameter - this, in mm.
  double drillDeltaMm = 0.30;
  /// A drill below this is not allowed: the via is left alone and reported, in mm.
  double minDrillMm = 0.2;
  /// DRC violation types about a via whose drill is to be reduced.
  std::vector<std::string> annularTypes{"annular_width"};
  /// DRC violation types about a dangling track segment / a dangling via, which are removed.
  std::vector<std::string> trackDanglingTypes{"track_dangling"};
  std::vector<std::string> viaDanglingTypes{"via_dangling"};
  /// A DRC position matches a SES item within this distance, in mm.
  double matchToleranceMm = 0.05;
  /// A dangling track is also matched on the length in its DRC description, within this, in mm.
  /// Negative: ignore the length.
  double lengthToleranceMm = 0.01;
  /// Add the padstack of the new drill to the library when the SES does not have it yet.
  bool addPadstacks = true;
  /// KiCad's SES import replaces the drill of a padstack that is named like the board's default via
  /// (600:300 on a net whose class has another drill) by the drill of the net class. A via the DRC
  /// still flags although its padstack already has the wanted drill is therefore given this much
  /// less drill, in um. 0: leave such a via alone and report it.
  double substitutedDrillStepUm = 1.0;
  /// Wires with one of these (type ...) are the locked tracks that the router sends back; KiCad does
  /// not import them, so they are not candidates for a removal.
  std::vector<std::string> ignoredWireTypes{"protect", "fix"};
};

struct RepairSesResult {
  std::string ses;
  Json report;
};

RepairSesResult repairSes(const std::string& ses, const Json& drc, const RepairSesOptions& options);

// ---- Options from the arguments of the MCP calls (flat JSON objects) ---------------------------------
// A list may be given as an array of strings or as one string with comma separated items.

ReleaseNetsOptions releaseNetsOptions(const Json& args);
PairRatioOptions pairRatioOptions(const Json& args);
std::vector<PairSpec> pairSpecs(const Json& args);
RepairSesOptions repairSesOptions(const Json& args);

}  // namespace freerouting::mcp
