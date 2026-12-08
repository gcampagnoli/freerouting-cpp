#include "freerouting/io/specctra/parser/PolygonWireScan.hpp"

#include "freerouting/io/specctra/parser/Keyword.hpp"
#include "freerouting/io/specctra/parser/ScopeKeyword.hpp"
#include "freerouting/io/specctra/parser/SpecctraDsnStreamReader.hpp"

#include <algorithm>
#include <exception>
#include <optional>

namespace freerouting::io::specctra::parser {

std::vector<std::pair<std::string, std::vector<std::string>>> PolygonWireScan::netsByLayer(
    const std::string& dsnText) {
  std::vector<std::pair<std::string, std::vector<std::string>>> result;
  try {
    SpecctraDsnStreamReader scanner = SpecctraDsnStreamReader::fromString(dsnText);
    int depth = 0;
    int wireDepth = -1;
    std::optional<std::string> wireLayer;
    std::optional<std::string> wireNet;
    Token prevToken;
    for (;;) {
      Token token = scanner.nextToken();
      if (token.isNull()) {
        break;
      }
      if (token.is(Keyword::OPEN_BRACKET)) {
        ++depth;
      } else if (token.is(Keyword::CLOSED_BRACKET)) {
        if (depth == wireDepth) {
          if (wireLayer) {
            auto entry = std::find_if(result.begin(), result.end(),
                                      [&](const auto& e) { return e.first == *wireLayer; });
            if (entry == result.end()) {
              result.emplace_back(*wireLayer, std::vector<std::string>{});
              entry = result.end() - 1;
            }
            if (wireNet && std::find(entry->second.begin(), entry->second.end(), *wireNet) == entry->second.end()) {
              entry->second.push_back(*wireNet);
            }
          }
          wireDepth = -1;
          wireLayer.reset();
          wireNet.reset();
        }
        --depth;
      } else if (prevToken.is(Keyword::OPEN_BRACKET)) {
        if (token.is(Keyword::WIRE) && wireDepth < 0) {
          wireDepth = depth;
        } else if (wireDepth >= 0 && depth == wireDepth + 1) {
          if (token.is(Keyword::POLYGON)) {
            Token layerToken = scanner.nextToken();
            if (layerToken.isString()) {
              wireLayer = layerToken.string();
            }
          } else if (token.is(Keyword::NET)) {
            wireNet = scanner.nextString();
          }
        }
      }
      prevToken = token;
    }
  } catch (const std::exception&) {
    return {};
  }
  return result;
}

}  // namespace freerouting::io::specctra::parser
