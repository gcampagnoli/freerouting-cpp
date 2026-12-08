#include "freerouting/io/specctra/parser/AutorouteSettings.hpp"

#include "freerouting/board/model/structure/LayerStructure.hpp"
#include "freerouting/datastructures/IdentifierType.hpp"
#include "freerouting/datastructures/IndentFileWriter.hpp"
#include "freerouting/io/specctra/parser/DsnFile.hpp"
#include "freerouting/io/specctra/parser/Keyword.hpp"
#include "freerouting/io/specctra/parser/LayerStructure.hpp"
#include "freerouting/io/specctra/parser/ScopeKeyword.hpp"
#include "freerouting/java_number.hpp"
#include "freerouting/logger/FRLogger.hpp"

namespace freerouting::io::specctra::parser {

using logger = freerouting::logger::FRLogger;

namespace {
std::string at(const IJFlexScanner& scanner) { return " at '" + scanner.getScopeIdentifier() + "'"; }
}  // namespace

std::optional<settings::RouterSettings> AutorouteSettings::readScope(IJFlexScanner& scanner,
                                                                     const LayerStructure& layerStructure) {
  settings::RouterSettings result;
  result.setLayerCount(static_cast<int>(layerStructure.layers.size()));
  bool withAutoroute = true;
  bool withPostroute = true;
  Token nextToken;
  for (;;) {
    Token prevToken = nextToken;
    nextToken = scanner.nextToken();
    if (nextToken.isNull()) {
      logger::warn("AutorouteSettings.read_scope: unexpected end of file" + at(scanner));
      return std::nullopt;
    }
    if (nextToken.is(Keyword::CLOSED_BRACKET)) {
      break;
    }
    if (prevToken.is(Keyword::OPEN_BRACKET)) {
      if (nextToken.is(Keyword::FANOUT)) {
        DsnFile::readOnOffScope(scanner);
      } else if (nextToken.is(Keyword::AUTOROUTE)) {
        withAutoroute = DsnFile::readOnOffScope(scanner);
      } else if (nextToken.is(Keyword::POSTROUTE)) {
        withPostroute = DsnFile::readOnOffScope(scanner);
      } else if (nextToken.is(Keyword::VIAS)) {
        result.setViasAllowed(DsnFile::readOnOffScope(scanner));
      } else if (nextToken.is(Keyword::VIA_COSTS)) {
        result.setViaCosts(DsnFile::readIntegerScope(scanner));
      } else if (nextToken.is(Keyword::PLANE_VIA_COSTS)) {
        result.setPlaneViaCosts(DsnFile::readIntegerScope(scanner));
      } else if (nextToken.is(Keyword::START_RIPUP_COSTS)) {
        result.setStartRipupCosts(DsnFile::readIntegerScope(scanner));
      } else if (nextToken.is(Keyword::LAYER_RULE)) {
        if (!readLayerRule(scanner, layerStructure, result)) {
          return std::nullopt;
        }
      } else {
        ScopeKeyword::skipScope(scanner);
      }
    }
  }
  result.setRunRouter(withAutoroute);
  result.setRunOptimizer(withPostroute);
  return result;
}

bool AutorouteSettings::readLayerRule(IJFlexScanner& scanner, const LayerStructure& layerStructure,
                                      settings::RouterSettings& settings) {
  scanner.yybegin(SpecctraDsnStreamReader::NAME);
  Token nextToken = scanner.nextToken();
  if (!nextToken.isString()) {
    logger::warn("AutorouteSettings.read_layer_rule: String expected" + at(scanner));
    return false;
  }
  int layerIndex = layerStructure.getNo(nextToken.string());
  if (layerIndex < 0) {
    logger::warn("AutorouteSettings.read_layer_rule: layer not found" + at(scanner));
    return false;
  }
  for (;;) {
    Token prevToken = nextToken;
    nextToken = scanner.nextToken();
    if (nextToken.isNull()) {
      logger::warn("AutorouteSettings.read_layer_rule: unexpected end of file" + at(scanner));
      return false;
    }
    if (nextToken.is(Keyword::CLOSED_BRACKET)) {
      break;
    }
    if (prevToken.is(Keyword::OPEN_BRACKET)) {
      if (nextToken.is(Keyword::ACTIVE)) {
        settings.setLayerActive(layerIndex, DsnFile::readOnOffScope(scanner));
      } else if (nextToken.is(Keyword::PREFERRED_DIRECTION)) {
        bool prefDirIsHorizontal = true;
        nextToken = scanner.nextToken();
        if (nextToken.is(Keyword::VERTICAL)) {
          prefDirIsHorizontal = false;
        } else if (!nextToken.is(Keyword::HORIZONTAL)) {
          logger::warn("AutorouteSettings.read_layer_rule: unexpected key word" + at(scanner));
          return false;
        }
        settings.setPreferredDirectionIsHorizontal(layerIndex, prefDirIsHorizontal);
        nextToken = scanner.nextToken();
        if (!nextToken.is(Keyword::CLOSED_BRACKET)) {
          logger::warn("AutorouteSettings.read_layer_rule: closing bracket expected" + at(scanner));
          return false;
        }
      } else if (nextToken.is(Keyword::PREFERRED_DIRECTION_TRACE_COSTS)) {
        settings.setPreferredDirectionTraceCosts(layerIndex, DsnFile::readFloatScope(scanner));
      } else if (nextToken.is(Keyword::AGAINST_PREFERRED_DIRECTION_TRACE_COSTS)) {
        settings.setAgainstPreferredDirectionTraceCosts(layerIndex, DsnFile::readFloatScope(scanner));
      } else {
        ScopeKeyword::skipScope(scanner);
      }
    }
  }
  return true;
}

void AutorouteSettings::writeScope(datastructures::IndentFileWriter& file, const settings::RouterSettings& settingsIn,
                                   const board::model::structure::LayerStructure& layerStructure,
                                   const datastructures::IdentifierType& identifierType) {
  // getRunRouter() lazily creates the autorouter settings in Java; work on a copy.
  settings::RouterSettings settings = settingsIn;
  file.startScope();
  file.write("autoroute_settings");
  file.newLine();
  file.write("(autoroute ");
  file.write(settings.getRunRouter() ? "on)" : "off)");
  file.newLine();
  file.write("(postroute ");
  file.write(settings.getRunOptimizer() ? "on)" : "off)");
  file.newLine();
  file.write("(vias ");
  file.write(settings.getViasAllowed() ? "on)" : "off)");
  file.newLine();
  file.write("(via_costs ");
  file.write(std::to_string(settings.getViaCosts()));
  file.write(")");
  file.newLine();
  file.write("(plane_via_costs ");
  file.write(std::to_string(settings.getPlaneViaCosts()));
  file.write(")");
  file.newLine();
  file.write("(start_ripup_costs ");
  file.write(std::to_string(settings.getStartRipupCosts()));
  file.write(")");
  file.newLine();
  for (std::size_t i = 0; i < layerStructure.layers.size(); i++) {
    const auto& currentLayer = layerStructure.layers[i];
    int layer = static_cast<int>(i);
    file.startScope();
    file.write("layer_rule ");
    identifierType.write(currentLayer.name, file.stream());
    file.newLine();
    file.write("(active ");
    file.write(settings.getLayerActive(layer) ? "on)" : "off)");
    file.newLine();
    file.write("(preferred_direction ");
    file.write(settings.getPreferredDirectionIsHorizontal(layer) ? "horizontal)" : "vertical)");
    file.newLine();
    file.write("(preferred_direction_trace_costs ");
    file.write(javaFloatToString(static_cast<float>(settings.getPreferredDirectionTraceCosts(layer))));
    file.write(")");
    file.newLine();
    file.write("(against_preferred_direction_trace_costs ");
    file.write(javaFloatToString(static_cast<float>(settings.getAgainstPreferredDirectionTraceCosts(layer))));
    file.write(")");
    file.endScope();
  }
  file.endScope();
}

}  // namespace freerouting::io::specctra::parser
