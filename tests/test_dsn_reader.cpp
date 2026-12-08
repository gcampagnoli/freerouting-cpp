// Tests for the Specctra DSN scanner and reader.
#include <boost/test/unit_test.hpp>

#include "freerouting/board/facade/RoutingBoard.hpp"
#include "freerouting/core/library/BoardLibrary.hpp"
#include "freerouting/core/library/Packages.hpp"
#include "freerouting/core/library/Padstacks.hpp"
#include "freerouting/io/specctra/DsnReader.hpp"
#include "freerouting/io/specctra/SesWriter.hpp"
#include "freerouting/io/specctra/parser/Keyword.hpp"
#include "freerouting/io/specctra/parser/ScopeKeyword.hpp"
#include "freerouting/io/specctra/parser/SpecctraDsnStreamReader.hpp"
#include "freerouting/rules/BoardRules.hpp"

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>

using namespace freerouting;
using namespace freerouting::io::specctra;
using namespace freerouting::io::specctra::parser;

namespace {

std::filesystem::path repoFile(const std::string& relative) {
  return std::filesystem::path(FREEROUTING_REPO_ROOT) / relative;
}

io::BoardReadResult readFile(const std::string& relative) {
  std::ifstream in(repoFile(relative), std::ios::binary);
  BOOST_REQUIRE_MESSAGE(in.good(), "cannot open " + relative);
  return DsnReader::readBoard(in, nullptr, nullptr, relative);
}

}  // namespace

BOOST_AUTO_TEST_SUITE(dsn_reader)

BOOST_AUTO_TEST_CASE(scanner_tokenizes_basic_scope) {
  SpecctraDsnStreamReader scanner =
      SpecctraDsnStreamReader::fromString("(pcb board (resolution um 10) (layer F.Cu) -1.5 \"a b\")");
  BOOST_CHECK(scanner.nextToken().is(Keyword::OPEN_BRACKET));
  BOOST_CHECK(scanner.nextToken().is(Keyword::PCB_SCOPE));
  Token name = scanner.nextToken();
  BOOST_REQUIRE(name.isString());
  BOOST_CHECK_EQUAL(name.string(), "board");
  BOOST_CHECK(scanner.nextToken().is(Keyword::OPEN_BRACKET));
  BOOST_CHECK(scanner.nextToken().is(Keyword::RESOLUTION_SCOPE));
  Token unit = scanner.nextToken();
  BOOST_CHECK(unit.isString() || unit.isKeyword());
  Token ten = scanner.nextToken();
  BOOST_REQUIRE(ten.isInteger());
  BOOST_CHECK_EQUAL(ten.integer(), 10);
  BOOST_CHECK(scanner.nextToken().is(Keyword::CLOSED_BRACKET));
  BOOST_CHECK(scanner.nextToken().is(Keyword::OPEN_BRACKET));
  BOOST_CHECK(scanner.nextToken().is(Keyword::LAYER));
  Token layer = scanner.nextToken();
  BOOST_REQUIRE(layer.isString());
  BOOST_CHECK_EQUAL(layer.string(), "F.Cu");
  BOOST_CHECK(scanner.nextToken().is(Keyword::CLOSED_BRACKET));
  Token number = scanner.nextToken();
  BOOST_REQUIRE(number.isDouble());
  BOOST_CHECK_CLOSE(number.doubleValue(), -1.5, 1e-12);
  Token quoted = scanner.nextToken();
  BOOST_REQUIRE(quoted.isString());
  BOOST_CHECK_EQUAL(quoted.string(), "a b");
  BOOST_CHECK(scanner.nextToken().is(Keyword::CLOSED_BRACKET));
  BOOST_CHECK(scanner.nextToken().isNull());
}

BOOST_AUTO_TEST_CASE(rejects_non_dsn_input) {
  io::BoardReadResult result = DsnReader::readBoard(std::string("(foo bar)"), nullptr, nullptr);
  BOOST_CHECK(result.kind == io::BoardReadResult::Kind::PARSE_ERROR);
}

BOOST_AUTO_TEST_CASE(reads_tutorial_board) {
  io::BoardReadResult result = readFile("examples/tutorial_board/tutorial_board.dsn");
  BOOST_REQUIRE_MESSAGE(result.isSuccess(), "read failed: " + result.detail);
  const board::facade::RoutingBoard& board = *result.board;
  BOOST_CHECK_EQUAL(board.getLayerCount(), 2);
  BOOST_CHECK_GT(board.rules->nets.maxNetNumber(), 0);
  BOOST_CHECK_GT(board.library->padstacks->count(), 0);
}

BOOST_AUTO_TEST_CASE(reads_boards_with_components) {
  struct Expected {
    const char* file;
    int minComponents;
    bool hasWires;
  };
  const Expected cases[] = {
      {"fixtures/Issue954-circle.dsn", 1, false},
      {"fixtures/Cross-class-clearance-garland.dsn", 8, false},
      {"fixtures/Bga-partial-escape-garland-4layer.dsn", 3, false},
      {"fixtures/Creepage-relay-slot-garland.dsn", 4, false},
      {"fixtures/Issue034-Green14SegLED.dsn", 37, false},
      {"fixtures/Issue029-hw48na.dsn", 160, true},
  };
  for (const Expected& expected : cases) {
    BOOST_TEST_CONTEXT(expected.file) {
      io::BoardReadResult result = readFile(expected.file);
      BOOST_REQUIRE_MESSAGE(result.isSuccess(), std::string(expected.file) + ": " + result.detail);
      const board::facade::RoutingBoard& board = *result.board;
      BOOST_CHECK_GE(board.components.count(), expected.minComponents);
      BOOST_CHECK_GT(board.library->packages->count(), 0);
      BOOST_CHECK_GT(board.getPins().size(), 0u);
      if (expected.hasWires) {
        BOOST_CHECK_GT(board.getTraces().size(), 0u);
      }
    }
  }
}

// Slow: reads every fixture. Enabled only when FREEROUTING_ALL_FIXTURES is set.
BOOST_AUTO_TEST_CASE(reads_all_fixtures) {
  if (std::getenv("FREEROUTING_ALL_FIXTURES") == nullptr) {
    BOOST_TEST_MESSAGE("skipped (set FREEROUTING_ALL_FIXTURES to run)");
    return;
  }
  std::filesystem::path dir = repoFile("fixtures");
  int count = 0;
  for (const auto& entry : std::filesystem::directory_iterator(dir)) {
    if (entry.path().extension() != ".dsn") continue;
    std::string relative = "fixtures/" + entry.path().filename().string();
    std::ifstream probe(entry.path(), std::ios::binary);
    char first = 0;
    probe >> first;
    if (first != '(') continue;  // not a text DSN file (e.g. a binary attachment)
    BOOST_TEST_MESSAGE("reading " << relative);
    io::BoardReadResult result = readFile(relative);
    BOOST_CHECK_MESSAGE(result.kind != io::BoardReadResult::Kind::PARSE_ERROR &&
                            result.kind != io::BoardReadResult::Kind::IO_ERROR,
                        relative + ": " + result.detail + result.ioError);
    ++count;
  }
  BOOST_CHECK_GT(count, 0);
}

BOOST_AUTO_TEST_SUITE_END()

BOOST_AUTO_TEST_SUITE(ses_writer)

BOOST_AUTO_TEST_CASE(formats_placement_rotation) {
  BOOST_CHECK_EQUAL(SesWriter::formatPlacementRotation(90.0), "90");
  BOOST_CHECK_EQUAL(SesWriter::formatPlacementRotation(0.0), "0");
  BOOST_CHECK_EQUAL(SesWriter::formatPlacementRotation(270.5), "270.5");
  BOOST_CHECK_EQUAL(SesWriter::formatPlacementRotation(-45.25), "-45.25");
}

BOOST_AUTO_TEST_CASE(writes_session_with_wires) {
  io::BoardReadResult result = readFile("fixtures/Issue029-hw48na.dsn");
  BOOST_REQUIRE_MESSAGE(result.isSuccess(), result.detail);
  std::ostringstream out;
  SesWriter::write(*result.board, out, "hw48na.dsn");
  const std::string ses = out.str();
  BOOST_CHECK(ses.rfind("(session hw48na.ses", 0) == 0);
  BOOST_CHECK(ses.find("(base_design hw48na.dsn)") != std::string::npos);
  BOOST_CHECK(ses.find("(placement") != std::string::npos);
  BOOST_CHECK(ses.find("(place ") != std::string::npos);
  BOOST_CHECK(ses.find("(was_is") != std::string::npos);
  BOOST_CHECK(ses.find("(routes") != std::string::npos);
  BOOST_CHECK(ses.find("(library_out") != std::string::npos);
  BOOST_CHECK(ses.find("(network_out") != std::string::npos);
  BOOST_CHECK(ses.find("(wire") != std::string::npos);
  BOOST_CHECK(ses.find("(path ") != std::string::npos);
  long depth = 0;
  for (char c : ses) {
    if (c == '(') ++depth;
    if (c == ')') --depth;
    BOOST_REQUIRE_GE(depth, 0);
  }
  BOOST_CHECK_EQUAL(depth, 0);
  std::ofstream(std::filesystem::temp_directory_path() / "freerouting_hw48na.ses") << ses;
}

BOOST_AUTO_TEST_SUITE_END()
