// Debug view: board snapshot, JSON round trip, rendering and publication.
#include <boost/test/unit_test.hpp>

#include "freerouting/board/facade/RoutingBoard.hpp"
#include "freerouting/core/HeadlessSession.hpp"
#include "freerouting/core/RoutingJob.hpp"
#include "freerouting/debugview/BoardSnapshot.hpp"
#include "freerouting/debugview/DebugPublisher.hpp"
#include "freerouting/debugview/SnapshotRenderer.hpp"
#include "freerouting/mcp/Json.hpp"

#include <filesystem>
#include <fstream>
#include <sstream>

using namespace freerouting;

namespace {

void loadFixture(core::RoutingJob& job, const char* name) {
  std::ifstream in(std::filesystem::path(FREEROUTING_REPO_ROOT) / "fixtures" / name, std::ios::binary);
  BOOST_REQUIRE(in.good());
  std::stringstream text;
  text << in.rdbuf();
  std::string error;
  BOOST_REQUIRE_MESSAGE(core::prepareDsnJob(job, text.str(), name, {}, error), error);
}

}  // namespace

BOOST_AUTO_TEST_SUITE(debug_view)

BOOST_AUTO_TEST_CASE(snapshot_reads_the_board_without_changing_it) {
  core::RoutingJob job;
  loadFixture(job, "Cross-class-clearance-garland.dsn");
  const std::string before = job.board->getHash();
  debugview::BoardSnapshot snapshot = debugview::captureBoard(*job.board);
  BOOST_CHECK_EQUAL(job.board->getHash(), before);
  BOOST_CHECK(snapshot.connections > 0);
  BOOST_CHECK(snapshot.unrouted > 0);
  BOOST_CHECK_EQUAL(snapshot.unrouted, static_cast<int>(snapshot.airlines.size()));
  BOOST_CHECK(!snapshot.layers.empty());
  BOOST_CHECK(!snapshot.pinList.empty());
  BOOST_CHECK(snapshot.bx1 > snapshot.bx0);

  debugview::BoardSnapshot back =
      debugview::BoardSnapshot::fromJson(mcp::Json::parse(snapshot.toJson(true).dump()));
  BOOST_CHECK_EQUAL(back.connections, snapshot.connections);
  BOOST_CHECK_EQUAL(back.unrouted, snapshot.unrouted);
  BOOST_CHECK_EQUAL(back.violations, snapshot.violations);
  BOOST_CHECK_EQUAL(back.pinList.size(), snapshot.pinList.size());
  BOOST_CHECK_EQUAL(back.airlines.size(), snapshot.airlines.size());
  BOOST_CHECK_EQUAL(back.traceList.size(), snapshot.traceList.size());
  BOOST_CHECK_EQUAL(back.layers.size(), snapshot.layers.size());

  debugview::RenderOptions options;
  options.widthPx = 400;
  std::string png = debugview::renderRaster(back, options).encodePng();
  BOOST_REQUIRE(png.size() > 8);
  BOOST_CHECK_EQUAL(png.substr(1, 3), "PNG");
  std::string svg = debugview::renderSvg(back, options);
  BOOST_CHECK(svg.find("<svg") == 0);
}

BOOST_AUTO_TEST_CASE(zlib_stream_is_well_formed) {
  // Header, and the Adler-32 of "abcabcabcabc" at the end (big endian).
  std::string z = debugview::zlibCompress("abcabcabcabc");
  BOOST_REQUIRE(z.size() > 6);
  BOOST_CHECK_EQUAL(static_cast<unsigned char>(z[0]), 0x78);
  BOOST_CHECK_EQUAL((static_cast<unsigned char>(z[0]) * 256 + static_cast<unsigned char>(z[1])) % 31, 0);
  BOOST_CHECK_EQUAL(z.substr(z.size() - 4), std::string("\x1d\xe0\x04\x99", 4));
}

BOOST_AUTO_TEST_CASE(publisher_writes_the_channel_files) {
  namespace fs = std::filesystem;
  fs::path dir = fs::temp_directory_path() / "freerouting-debug-test";
  fs::remove_all(dir);
  debugview::DebugPublisher::configure(dir, debugview::PublishMode::ALWAYS, 0.0);
  core::RoutingJob job;
  loadFixture(job, "Cross-class-clearance-garland.dsn");
  job.debug.channel = "test/zone1";
  debugview::DebugPublisher::publish(job, {"routing", 1, "pass 1", true, std::nullopt, {}});
  debugview::DebugPublisher::publish(job, {"routing", 2, "pass 2", true, std::nullopt, {}});
  // No channel: nothing.
  core::RoutingJob silent;
  loadFixture(silent, "Cross-class-clearance-garland.dsn");
  debugview::DebugPublisher::publish(silent, {"routing", 1, "", true, std::nullopt, {}});
  debugview::DebugPublisher::configure(debugview::DebugPublisher::defaultDirectory(), debugview::PublishMode::OFF);

  fs::path channel = dir / "channels" / "test" / "zone1";
  BOOST_REQUIRE(fs::exists(channel / "latest.json"));
  std::ifstream latest(channel / "latest.json", std::ios::binary);
  std::stringstream text;
  text << latest.rdbuf();
  debugview::BoardSnapshot snapshot = debugview::BoardSnapshot::fromJson(mcp::Json::parse(text.str()));
  BOOST_CHECK_EQUAL(snapshot.seq, 2);
  BOOST_CHECK_EQUAL(snapshot.pass, 2);
  BOOST_CHECK_EQUAL(snapshot.channel, "test/zone1");
  std::ifstream history(channel / "history.jsonl");
  int lines = 0;
  for (std::string line; std::getline(history, line);) lines++;
  history.close();
  latest.close();
  BOOST_CHECK_EQUAL(lines, 2);
  int channels = 0;
  for (const auto& entry : fs::recursive_directory_iterator(dir / "channels")) {
    if (entry.path().filename() == "latest.json") channels++;
  }
  BOOST_CHECK_EQUAL(channels, 1);
  fs::remove_all(dir);
}

BOOST_AUTO_TEST_SUITE_END()
