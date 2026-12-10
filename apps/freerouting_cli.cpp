// Command line router: reads a Specctra design (.dsn), routes and optimizes it with the routing
// pipeline and writes the Specctra session (.ses).
//
//   freerouting_cli -de <design.dsn> -do <session.ses> [--router.<path>=<value> ...] [-mp n] [-mt n]
//
// The board preparation follows HeadlessRoutingSession.Builder.prepare() of the Java version for a
// DSN design without rules file, KiCad sidecars, initial session or routing scope.

#include "freerouting/autoroute/pipeline/RoutingPipeline.hpp"
#include "freerouting/autoroute/study/BoardStudy.hpp"
#include "freerouting/board/facade/RoutingBoard.hpp"
#include "freerouting/core/BoardSettingsApplier.hpp"
#include "freerouting/core/RoutingJob.hpp"
#include "freerouting/drc/ClearanceBaseline.hpp"
#include "freerouting/drc/DesignRulesChecker.hpp"
#include "freerouting/io/BoardReadResult.hpp"
#include "freerouting/io/specctra/DsnReader.hpp"
#include "freerouting/io/specctra/SesWriter.hpp"
#include "freerouting/logger/FRLogger.hpp"
#include "freerouting/rules/DifferentialPairDetector.hpp"
#include "freerouting/settings/SettingsMerger.hpp"

#include <algorithm>
#include <chrono>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

using namespace freerouting;
using Log = freerouting::logger::FRLogger;

#ifdef FREEROUTING_MIMALLOC
namespace freerouting {
const char* allocatorName();  // apps/mimalloc_override.cpp
}
#endif

namespace {

void printUsage() {
  std::cerr << "usage: freerouting_cli -de <design.dsn> -do <session.ses> [options]\n"
               "  --router.<path>=<value>   router setting (e.g. --router.autorouter.max_passes=20,\n"
               "                            --router.optimizer.enabled=true, --router.fanout.enabled=true)\n"
               "  -mp <n>                   maximum autorouter passes (deprecated alias)\n"
               "  -mt <n>                   0 disables the optimizer (deprecated alias)\n"
               "  -ll <level>               log level: trace, debug, info, warn, error, off (default info)\n"
               "  -study <file|->           write the board study report (diagnostic; '-' = stdout);\n"
               "                            without -do the board is studied, not routed\n"
               "  -study-min-group <n>      critical mass of a group task in the study (default 16)\n";
}

std::string readFile(const std::string& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) {
    throw std::runtime_error("cannot open '" + path + "'");
  }
  std::ostringstream ss;
  ss << in.rdbuf();
  return ss.str();
}

/// HeadlessRoutingSession.prepareBoardConnectivity (DSN design).
void prepareBoardConnectivity(board::facade::RoutingBoard& board, const settings::RouterSettings& routerSettings) {
  board.expandBoundingBoxToIncludeAllItems();
  board.reduceNetsOfRouteItems();
  bool fixKicadFootprints = routerSettings.fixKicadFootprints.value_or(false);
  int tiePads[1] = {0};
  board.connectNetlessPads(false, fixKicadFootprints, tiePads);
  board.clusterNetTies();
  rules::DifferentialPairDetector::detectAndRegister(*board.rules);
}

/// HeadlessRoutingSession.captureInitialClearanceBaseline.
void captureInitialClearanceBaseline(board::facade::RoutingBoard& board) {
  std::vector<drc::ClearanceViolation> initialViolations = drc::DesignRulesChecker(board).getAllClearanceViolations();
  board.preExistingClearanceViolationsCount = static_cast<int>(initialViolations.size());
  int unfixable = 0;
  for (const drc::ClearanceViolation& v : initialViolations) {
    if (v.isUnfixable()) {
      unfixable++;
    }
  }
  board.unfixableClearanceViolationsCount = unfixable;
  board.clearanceBaseline = std::make_shared<drc::ClearanceBaseline>(initialViolations);
}

}  // namespace

int main(int argc, char** argv) {
  std::vector<std::string> args(argv + 1, argv + argc);
  std::string designPath;
  std::string outputPath;
  std::string studyPath;
  autoroute::study::BoardStudyOptions studyOptions;
  for (size_t i = 0; i < args.size(); i++) {
    if (args[i] == "-de" && i + 1 < args.size()) {
      designPath = args[i + 1];
    } else if (args[i] == "-do" && i + 1 < args.size()) {
      outputPath = args[i + 1];
    } else if (args[i] == "-study" && i + 1 < args.size()) {
      studyPath = args[i + 1];
    } else if (args[i] == "-study-min-group" && i + 1 < args.size()) {
      studyOptions.minGroupSize = std::max(1, std::stoi(args[i + 1]));
    } else if (args[i] == "-ll" && i + 1 < args.size()) {
      std::string level = args[i + 1];
      if (level == "trace") Log::setLevel(freerouting::logger::LogLevel::Trace);
      else if (level == "debug") Log::setLevel(freerouting::logger::LogLevel::Debug);
      else if (level == "info") Log::setLevel(freerouting::logger::LogLevel::Info);
      else if (level == "warn") Log::setLevel(freerouting::logger::LogLevel::Warn);
      else if (level == "error") Log::setLevel(freerouting::logger::LogLevel::Error);
      else if (level == "off") Log::setLevel(freerouting::logger::LogLevel::Off);
    } else if (args[i] == "-h" || args[i] == "--help") {
      printUsage();
      return 0;
    }
  }
  if (designPath.empty() || (outputPath.empty() && studyPath.empty())) {
    printUsage();
    return 2;
  }

  try {
    auto start = std::chrono::steady_clock::now();
#ifdef FREEROUTING_MIMALLOC
    Log::info(std::string("Memory allocator: ") + freerouting::allocatorName() + ".");
#else
    Log::info("Memory allocator: system default.");
#endif
    std::string designBytes = readFile(designPath);
    std::string designName = std::filesystem::path(designPath).filename().string();

    core::RoutingJob job;
    job.name = designName;
    job.shortName = std::filesystem::path(designPath).stem().string();

    // Settings: defaults < DSN file < command line.
    settings::SettingsMerger merger;
    merger.addOrReplaceSource(std::make_shared<settings::sources::DefaultSettingsSource>());
    {
      std::istringstream dsnStream(designBytes);
      merger.addOrReplaceSource(std::make_shared<settings::sources::DsnFileSettings>(dsnStream, designName));
    }
    merger.addOrReplaceSource(std::make_shared<settings::sources::CliSettings>(args));
    auto routerSettings = std::make_shared<settings::RouterSettings>(merger.merge());
    job.routerSettings = routerSettings;

    io::BoardReadResult readResult = io::specctra::DsnReader::readBoard(designBytes, nullptr, nullptr, designName);
    if (!readResult.isSuccess() || readResult.board == nullptr) {
      Log::error("Couldn't read '" + designPath + "': " + readResult.detail);
      return 1;
    }
    std::shared_ptr<board::facade::RoutingBoard> board = readResult.board;
    job.board = board;

    int boardLayerCount = board->getLayerCount();
    if (routerSettings->getLayerCount() != boardLayerCount) {
      routerSettings->setLayerCount(boardLayerCount);
    }
    routerSettings->applyBoardSpecificOptimizations(*board);
    routerSettings->applyNetClassExclusions(board.get());
    core::BoardSettingsApplier().applyAll(board.get(), &job);
    prepareBoardConnectivity(*board, *routerSettings);
    captureInitialClearanceBaseline(*board);

    if (!studyPath.empty()) {
      if (studyPath == "-") {
        autoroute::study::writeBoardStudy(*board, studyOptions, std::cout);
      } else {
        std::ofstream studyOut(studyPath, std::ios::binary);
        if (!studyOut) {
          Log::error("Cannot write '" + studyPath + "'");
          return 1;
        }
        autoroute::study::writeBoardStudy(*board, studyOptions, studyOut);
      }
      if (outputPath.empty()) return 0;
    }

    job.state = core::RoutingJobState::RUNNING;
    std::unique_ptr<autoroute::pipeline::RoutingPipeline> pipeline =
        autoroute::pipeline::RoutingPipeline::createForHeadless(job);
    pipeline->run();
    job.state = core::RoutingJobState::COMPLETED;

    std::ofstream out(outputPath, std::ios::binary);
    if (!out) {
      Log::error("Cannot write '" + outputPath + "'");
      return 1;
    }
    std::string sessionName = job.name;
    io::specctra::SesWriter::write(*job.board, out, sessionName);
    out.close();

    double seconds =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    Log::info("Routing of '" + designName + "' finished in " + Log::formatDuration(seconds) +
                 "; session written to '" + outputPath + "'.");
    return 0;
  } catch (const std::exception& e) {
    Log::error("Routing of '" + designPath + "' failed", &e);
    return 1;
  }
}
