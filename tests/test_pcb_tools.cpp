// Tests for the board post-processing tools: release_nets, pair_route_ratio, repair_ses.
#include <boost/test/unit_test.hpp>

#include "freerouting/board/facade/RoutingBoard.hpp"
#include "freerouting/core/HeadlessSession.hpp"
#include "freerouting/core/RoutingJob.hpp"
#include "freerouting/mcp/Json.hpp"
#include "freerouting/mcp/McpServer.hpp"
#include "freerouting/mcp/PcbTools.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <sstream>

using namespace freerouting;
using namespace freerouting::mcp;

namespace {

bool has(const std::string& text, const std::string& part) { return text.find(part) != std::string::npos; }

size_t count(const std::string& text, const std::string& part) {
  size_t n = 0;
  for (size_t at = text.find(part); at != std::string::npos; at = text.find(part, at + part.size())) n++;
  return n;
}

const char* kDsn =
    "(pcb t (parser (string_quote \")) (resolution um 10) (unit um)\n"
    "  (structure\n"
    "    (layer F.Cu (type signal) (property (index 0)))\n"
    "    (layer In1 (type signal) (property (index 1)))\n"
    "  )\n"
    "  (wiring\n"
    "    (wire (path F.Cu 200  1000 -1000  2000 -1000)(net ADC5_D0)(type fix))\n"
    "    (wire (path F.Cu 200  3000 -1000  4000 -1000)(net ADC5_D1)(type fix))\n"
    "    (wire (path F.Cu 200  5000 -1000  6000 -1000)(net AGND)(type route))\n"
    "    (via \"Via[0-3]_600:300_um\"  2000 -1000 (net ADC5_D0)(type fix))\n"
    "    (wire (path F.Cu 200  7000 -1000  8000 -1000)(net ADC5_D2))\n"
    "    (wire (path F.Cu 200  9000 -1000  9500 -1000)(net ADC5_KEEP)(type fix))\n"
    "  )\n"
    ")\n";

const char* kReference =
    "(pcb r (parser) (resolution um 10) (unit um)\n"
    "  (wiring\n"
    "    (wire (path F.Cu 200  2000 -1000  1000 -1000)(net ADC5_D0)(type route))\n"
    "    (via \"Via[0-3]_600:300_um\"  2000.004 -1000 (net ADC5_D0)(type route))\n"
    "  )\n"
    ")\n";

const char* kSes =
    "(session s\n"
    "  (base_design d)\n"
    "  (placement\n"
    "    (resolution um 10)\n"
    "  )\n"
    "  (routes \n"
    "    (resolution um 10)\n"
    "    (parser\n"
    "      (host_cad \"KiCad's Pcbnew\")\n"
    "    )\n"
    "    (library_out \n"
    "      (padstack \"Via[0-3]_600:400_um\"\n"
    "        (shape\n"
    "          (circle F.Cu 6000 0 0)\n"
    "        )\n"
    "        (attach off)\n"
    "      )\n"
    "    )\n"
    "    (network_out \n"
    "      (net AGND\n"
    "        (wire\n"
    "          (path F.Cu 2000\n"
    "            100000 -50000\n"
    "            200000 -50000\n"
    "            350000 -50000\n"
    "          )\n"
    "        )\n"
    "        (via \"Via[0-3]_600:400_um\" 150000 -80000\n"
    "        )\n"
    "      )\n"
    "      (net \"X Y\"\n"
    "        (via \"Via[0-3]_600:400_um\" 400000 -90000\n"
    "        )\n"
    "      )\n"
    "    )\n"
    "  )\n"
    ")\n";

// KiCad's DRC JSON, here with the Italian descriptions of the real files.
const char* kDrc =
    "{\"coordinate_units\": \"mm\", \"violations\": [\n"
    " {\"type\": \"annular_width\", \"items\": [{\"description\": \"Via [AGND] su F.Cu - B.Cu\", \"pos\": {\"x\": 15.0, \"y\": 8.0}, \"uuid\": \"a\"}]},\n"
    " {\"type\": \"track_dangling\", \"items\": [{\"description\": \"Pista [AGND] su F.Cu, lung. 15,0000 mm\", \"pos\": {\"x\": 35.0, \"y\": 5.0}, \"uuid\": \"b\"}]},\n"
    " {\"type\": \"via_dangling\", \"items\": [{\"description\": \"Via [X Y] su F.Cu - B.Cu\", \"pos\": {\"x\": 40.0, \"y\": 9.0}, \"uuid\": \"c\"}]},\n"
    " {\"type\": \"silk_overlap\", \"items\": [{\"description\": \"Via [AGND] su F.Cu\", \"pos\": {\"x\": 15.0, \"y\": 8.0}, \"uuid\": \"d\"}]}\n"
    "]}";

}  // namespace

BOOST_AUTO_TEST_SUITE(pcb_tools)

BOOST_AUTO_TEST_CASE(release_nets_changes_only_the_chosen_nets) {
  ReleaseNetsOptions options;
  options.netPrefixes = {"ADC5_"};
  options.excludeNets = {"ADC5_KEEP"};
  options.layerTypes = {{"In1", "power"}, {"Nowhere", "power"}};
  ReleaseNetsResult r = releaseNets(kDsn, std::string(kReference), options);

  // ADC5_D0 is protected by the reference (the via too, 4 nm off: same 20 um cell): locked, not released.
  BOOST_CHECK(has(r.dsn, "(net ADC5_D0)(type fix))"));
  BOOST_CHECK(has(r.dsn, "(net ADC5_D1)(type route))"));
  BOOST_CHECK(has(r.dsn, "(net AGND)(type fix))"));
  BOOST_CHECK(has(r.dsn, "(net ADC5_D2)(type route))"));  // had no type: added
  BOOST_CHECK(has(r.dsn, "(net ADC5_KEEP)(type fix))"));  // excluded
  BOOST_CHECK(has(r.dsn, "(layer In1 (type power)"));
  BOOST_CHECK(has(r.dsn, "(layer F.Cu (type signal)"));
  BOOST_CHECK_EQUAL(r.report["released"]["wires"].asNumber(), 2);
  BOOST_CHECK_EQUAL(r.report["released"]["vias"].asNumber(), 0);
  BOOST_CHECK_EQUAL(r.report["locked"]["protectedKept"].asNumber(), 2);
  BOOST_CHECK_EQUAL(r.report["layerTypesChanged"].items().size(), 1u);
  BOOST_CHECK_EQUAL(r.report["layersNotFound"].items().size(), 1u);
  BOOST_CHECK_EQUAL(r.releasedItems.items().size(), 2u);
  BOOST_CHECK_EQUAL(r.releasedItems.items()[0]["y1Mm"].asNumber(), 1.0);  // KiCad y is down
}

BOOST_AUTO_TEST_CASE(release_nets_parameters_are_honoured) {
  ReleaseNetsOptions options;
  options.netPrefixes = {"ADC5_", "AGND"};
  options.releasedType = "protect";
  options.lockOthers = false;
  ReleaseNetsResult r = releaseNets(kDsn, std::nullopt, options);
  BOOST_CHECK_EQUAL(count(r.dsn, "(type protect)"), 6u);  // every wire and the via of the chosen nets
  BOOST_CHECK_EQUAL(count(r.dsn, "(type fix)"), 0u);
  ReleaseNetsOptions none;
  BOOST_CHECK_THROW(releaseNets(kDsn, std::nullopt, none), std::runtime_error);
}

BOOST_AUTO_TEST_CASE(repair_ses_retunes_vias_and_drops_dangling_items) {
  RepairSesOptions options;
  RepairSesResult r = repairSes(kSes, Json::parse(kDrc), options);
  // The annular via is on the 600:300 padstack now, which the library got.
  BOOST_CHECK(has(r.ses, "(via \"Via[0-3]_600:300_um\" 150000 -80000"));
  BOOST_CHECK(has(r.ses, "(padstack \"Via[0-3]_600:300_um\""));
  BOOST_CHECK(has(r.ses, "(padstack \"Via[0-3]_600:400_um\""));
  // The dangling segment is gone, the first one stays; the dangling via is gone.
  BOOST_CHECK(!has(r.ses, "350000"));
  BOOST_CHECK(has(r.ses, "100000 -50000"));
  BOOST_CHECK(has(r.ses, "200000 -50000"));
  BOOST_CHECK(!has(r.ses, "400000 -90000"));
  BOOST_CHECK_EQUAL(r.report["annular"]["retuned"].asNumber(), 1);
  BOOST_CHECK_EQUAL(r.report["dangling"]["tracksRemoved"].asNumber(), 1);
  BOOST_CHECK_EQUAL(r.report["dangling"]["viasRemoved"].asNumber(), 1);
  BOOST_CHECK_EQUAL(r.report["padstacksAdded"].items().size(), 1u);
  // The result is still a well formed SES: the same parentheses.
  BOOST_CHECK_EQUAL(count(r.ses, "("), count(r.ses, ")"));
}

BOOST_AUTO_TEST_CASE(repair_ses_parameters_are_honoured) {
  RepairSesOptions options;
  options.drillDeltaMm = 0.45;  // 0.60 - 0.45 = 0.15 mm, below the default minimum of 0.2
  RepairSesResult blocked = repairSes(kSes, Json::parse(kDrc), options);
  BOOST_CHECK_EQUAL(blocked.report["annular"]["retuned"].asNumber(), 0);
  BOOST_CHECK_EQUAL(blocked.report["annular"]["notFixable"].items().size(), 1u);
  options.minDrillMm = 0.1;
  options.matchToleranceMm = 0.001;
  options.lengthToleranceMm = -1;  // ignore the length
  RepairSesResult tight = repairSes(kSes, Json::parse(kDrc), options);
  BOOST_CHECK(has(tight.ses, "Via[0-3]_600:150_um"));
  // A violation type that is not listed is not acted on.
  options = RepairSesOptions{};
  options.annularTypes = {"no_such_type"};
  RepairSesResult none = repairSes(kSes, Json::parse(kDrc), options);
  BOOST_CHECK_EQUAL(none.report["annular"]["violations"].asNumber(), 0);
  // The length decides: a wrong one leaves the track.
  std::string wrong = kDrc;
  wrong.replace(wrong.find("15,0000"), 7, "99,0000");
  RepairSesResult kept = repairSes(kSes, Json::parse(wrong), RepairSesOptions{});
  BOOST_CHECK_EQUAL(kept.report["dangling"]["tracksRemoved"].asNumber(), 0);
  BOOST_CHECK_EQUAL(kept.report["dangling"]["unmatched"].items().size(), 1u);
}

BOOST_AUTO_TEST_CASE(repair_ses_steps_below_a_drill_that_kicad_did_not_use) {
  // The padstack already says 600:300 and the DRC still flags the via: KiCad used the net class drill.
  std::string ses = kSes;
  for (size_t at = ses.find("600:400"); at != std::string::npos; at = ses.find("600:400")) ses.replace(at, 7, "600:300");
  RepairSesResult r = repairSes(ses, Json::parse(kDrc), RepairSesOptions{});
  BOOST_CHECK(has(r.ses, "(via \"Via[0-3]_600:299_um\" 150000 -80000"));
  BOOST_CHECK(has(r.ses, "(padstack \"Via[0-3]_600:299_um\""));
  BOOST_CHECK_EQUAL(r.report["annular"]["retuned"].asNumber(), 1);
  BOOST_CHECK_EQUAL(r.report["annular"]["drillNotUsedByKiCad"].asNumber(), 1);
  // A locked (type protect) wire is not a candidate, an unlocked one at the same place is.
  std::string locked = ses;
  size_t wireAt = locked.find("(path F.Cu 2000");
  size_t pathEnd = locked.find("          )\n", wireAt);
  locked.insert(pathEnd + 12, "          (type protect)\n");
  RepairSesResult skipped = repairSes(locked, Json::parse(kDrc), RepairSesOptions{});
  BOOST_CHECK_EQUAL(skipped.report["sesWiresIgnored"].asNumber(), 1);
  BOOST_CHECK_EQUAL(skipped.report["dangling"]["tracksRemoved"].asNumber(), 0);
  BOOST_CHECK_EQUAL(skipped.report["dangling"]["unmatched"].items().size(), 1u);
  RepairSesOptions off;
  off.substitutedDrillStepUm = 0;
  RepairSesResult left = repairSes(ses, Json::parse(kDrc), off);
  BOOST_CHECK(!has(left.ses, "600:299"));
  BOOST_CHECK_EQUAL(left.report["annular"]["alreadyOk"].asNumber(), 1);
  // Not below minDrillMm.
  RepairSesOptions floor;
  floor.minDrillMm = 0.3;
  RepairSesResult blocked = repairSes(ses, Json::parse(kDrc), floor);
  BOOST_CHECK_EQUAL(blocked.report["annular"]["notFixable"].items().size(), 1u);
}

BOOST_AUTO_TEST_CASE(pair_route_ratio_measures_the_pads) {
  std::ifstream in(std::filesystem::path(FREEROUTING_REPO_ROOT) / "fixtures" / "Cross-class-clearance-garland.dsn", std::ios::binary);
  BOOST_REQUIRE(in.good());
  std::ostringstream text;
  text << in.rdbuf();
  core::RoutingJob job;
  job.name = "x.dsn";
  job.shortName = "x";
  std::string error;
  BOOST_REQUIRE_MESSAGE(core::prepareDsnJob(job, text.str(), "x.dsn", {}, error), error);

  std::vector<PairSpec> pairs(3);
  pairs[0].name = "bus";
  pairs[0].padsP = {"L1.1", "R1.1"};
  pairs[0].padsN = {"L2.1", "R2.1"};
  pairs[0].lengthP = 21.0;
  pairs[0].lengthN = 14.0;
  pairs[1].name = "no length";
  pairs[1].padsP = {"L1.1", "R1.1"};
  pairs[1].padsN = {"L2.1", "R2.1"};
  pairs[2].name = "lost";
  pairs[2].padsP = {"L1.1", "ZZ.1"};
  pairs[2].padsN = {"L2.1", "R2.1"};
  PairRatioOptions options;
  options.table = true;
  Json result = pairRouteRatio(*job.board, pairs, options);
  BOOST_REQUIRE_EQUAL(result["pairs"].items().size(), 3u);
  const Json& bus = result["pairs"].items()[0];
  BOOST_CHECK_CLOSE(bus["straightPMm"].asNumber(), 14.0, 0.01);
  BOOST_CHECK_CLOSE(bus["straightNMm"].asNumber(), 14.0, 0.01);
  BOOST_CHECK_CLOSE(bus["ratioP"].asNumber(), 1.5, 0.01);
  BOOST_CHECK_CLOSE(bus["ratioN"].asNumber(), 1.0, 0.01);
  BOOST_CHECK_CLOSE(bus["skewMm"].asNumber(), 7.0, 0.01);
  BOOST_CHECK_EQUAL(bus["netP"].asString(), "B");
  BOOST_CHECK_EQUAL(bus["netN"].asString(), "D");
  BOOST_CHECK(!result["pairs"].items()[1].find("ratioP"));
  BOOST_CHECK(result["pairs"].items()[2].find("error") != nullptr);
  BOOST_CHECK_EQUAL(result["missingPads"].items().size(), 1u);
  BOOST_CHECK(has(result["table"].asString(), "bus"));
  // minDistanceMm: with a 20 mm minimum the 14 mm straight line counts as 20.
  options.minDistanceMm = 20.0;
  Json wide = pairRouteRatio(*job.board, pairs, options);
  BOOST_CHECK_CLOSE(wide["pairs"].items()[0]["ratioP"].asNumber(), 21.0 / 20.0, 0.01);
  options.padSeparator = "";
  BOOST_CHECK_THROW(pairRouteRatio(*job.board, pairs, options), std::runtime_error);
}

BOOST_AUTO_TEST_CASE(options_come_from_the_json_arguments) {
  ReleaseNetsOptions release = releaseNetsOptions(
      Json::parse("{\"netPrefixes\": \"A_, B_\", \"keyRoundingUm\": 5, \"layerTypes\": {\"In1\": \"power\"}}"));
  BOOST_CHECK_EQUAL(release.netPrefixes.size(), 2u);  // comma separated
  BOOST_CHECK_EQUAL(release.netPrefixes[1], " B_");
  BOOST_CHECK_EQUAL(release.keyRoundingUm, 5.0);
  BOOST_CHECK_EQUAL(release.layerTypes.at("In1"), "power");
  BOOST_CHECK_THROW(releaseNetsOptions(Json::parse("{\"keyRoundingUm\": \"x\"}")), std::runtime_error);
  std::vector<PairSpec> pairs = pairSpecs(Json::parse(
      "{\"pairs\": [{\"name\": \"p\", \"padsP\": [\"A.1\", \"B.2\"], \"padsN\": [\"A.3\", \"B.4\"], \"lengthP\": 5}]}"));
  BOOST_REQUIRE_EQUAL(pairs.size(), 1u);
  BOOST_CHECK(pairs[0].lengthP.has_value());
  BOOST_CHECK(!pairs[0].lengthN.has_value());
  BOOST_CHECK_THROW(pairSpecs(Json::parse("{\"pairs\": [{\"name\": \"p\", \"padsP\": [\"A.1\"]}]}")), std::runtime_error);
}

// The schemas list the design inputs as required, so that clients and models that take a schema
// literally send them; the handlers still take fileContent or jobId in their place.
BOOST_AUTO_TEST_CASE(schemas_list_the_design_inputs_as_required) {
  McpServer server;
  Json response = server.handle(Json::parse("{\"jsonrpc\":\"2.0\",\"id\":1,\"method\":\"tools/list\",\"params\":{}}"));
  std::map<std::string, std::vector<std::string>> required;
  for (const Json& tool : response["result"]["tools"].items()) {
    const std::string name = tool["name"].asString();
    if (name != "release_nets" && name != "pair_route_ratio" && name != "repair_ses") continue;
    const Json* list = tool["inputSchema"].find("required");
    BOOST_REQUIRE_MESSAGE(list != nullptr, name << " has no required list");
    for (const Json& key : list->items()) required[name].push_back(key.asString());
  }
  BOOST_REQUIRE_EQUAL(required.size(), 3u);
  auto listed = [&](const std::string& tool, const std::string& key) {
    const std::vector<std::string>& keys = required[tool];
    return std::find(keys.begin(), keys.end(), key) != keys.end();
  };
  BOOST_CHECK(listed("release_nets", "filePath"));
  BOOST_CHECK(listed("release_nets", "netPrefixes"));
  BOOST_CHECK(listed("release_nets", "outputPath"));
  BOOST_CHECK(listed("pair_route_ratio", "filePath"));
  BOOST_CHECK(listed("pair_route_ratio", "pairs"));
  BOOST_CHECK(listed("repair_ses", "sesPath"));
  BOOST_CHECK(listed("repair_ses", "drcPath"));
  BOOST_CHECK(listed("repair_ses", "outputPath"));

  // The server does not enforce the list: the design can still come as text.
  const std::string out = (std::filesystem::temp_directory_path() / "pcb_tools_schema_test.dsn").string();
  Json call = Json::object(
      {{"jsonrpc", "2.0"}, {"id", 2}, {"method", "tools/call"},
       {"params", Json::object({{"name", "release_nets"},
                                {"arguments", Json::object({{"fileContent", std::string(kDsn)},
                                                            {"netPrefixes", Json::array({Json("ADC5_")})},
                                                            {"outputPath", out}})}})}});
  Json answer = server.handle(call);
  const Json* isError = answer["result"].find("isError");
  BOOST_CHECK(isError == nullptr || !isError->asBool());
  BOOST_CHECK_GT(answer["result"]["structuredContent"]["released"]["nets"].asNumber(), 0.0);
  std::filesystem::remove(out);
  server.shutdown(true);
}

BOOST_AUTO_TEST_SUITE_END()
