#include "freerouting/io/specctra/parser/NetClass.hpp"

#include "freerouting/io/specctra/parser/DsnFile.hpp"
#include "freerouting/io/specctra/parser/Keyword.hpp"
#include "freerouting/io/specctra/parser/ScopeKeyword.hpp"
#include "freerouting/java_compat.hpp"
#include "freerouting/logger/FRLogger.hpp"

namespace freerouting::io::specctra::parser {

using logger = freerouting::logger::FRLogger;

std::optional<NetClass> NetClass::readScope(IJFlexScanner& scanner) {
  NetClass result;
  scanner.yybegin(SpecctraDsnStreamReader::NAME);
  result.name = scanner.nextString();
  std::vector<std::string> netsInTheClass = scanner.nextStringList();
  result.netList.assign(netsInTheClass.begin(), netsInTheClass.end());
  Token nextToken = scanner.nextToken();
  if (nextToken.is(Keyword::CLOSED_BRACKET)) {
    return result;
  }
  Token prevToken = nextToken;
  for (;;) {
    nextToken = scanner.nextToken();
    if (nextToken.isNull()) {
      logger::warn("NetClass.read_scope: unexpected end of file at '" + scanner.getScopeIdentifier() + "'");
      return std::nullopt;
    }
    if (nextToken.is(Keyword::CLOSED_BRACKET)) {
      break;
    }
    if (prevToken.is(Keyword::OPEN_BRACKET)) {
      if (nextToken.is(Keyword::RULE)) {
        std::optional<std::list<RulePtr>> rules = Rule::readScope(scanner);
        if (!rules) throwJavaNullPointer("NetClass.read_scope: rule");
        result.rules.insert(result.rules.end(), rules->begin(), rules->end());
      } else if (nextToken.is(Keyword::LAYER_RULE)) {
        std::optional<Rule::LayerRule> layerRule = Rule::readLayerRuleScope(scanner);
        // Java adds a possibly null layer rule and fails later on it.
        if (!layerRule) throwJavaNullPointer("NetClass.read_scope: layer rule");
        result.layerRules.push_back(std::move(*layerRule));
      } else if (nextToken.is(Keyword::VIA_RULE)) {
        result.viaRule = DsnFile::readStringScope(scanner);
      } else if (nextToken.is(Keyword::CIRCUIT)) {
        std::optional<Circuit::ReadScopeResult> currentRule = Circuit::readScope(scanner);
        if (currentRule) {
          result.maxTraceLength = currentRule->maxLength;
          result.minTraceLength = currentRule->minLength;
          result.useVia.insert(result.useVia.end(), currentRule->useVia.begin(), currentRule->useVia.end());
          result.useLayer.insert(result.useLayer.end(), currentRule->useLayer.begin(), currentRule->useLayer.end());
          result.circuit = std::move(currentRule);
        }
      } else if (nextToken.is(Keyword::CLEARANCE_CLASS)) {
        result.traceClearanceClass = DsnFile::readStringScope(scanner);
      } else if (nextToken.is(Keyword::SHOVE_FIXED)) {
        result.shoveFixed = DsnFile::readOnOffScope(scanner);
      } else if (nextToken.is(Keyword::PULL_TIGHT)) {
        result.pullTight = DsnFile::readOnOffScope(scanner);
      } else {
        ScopeKeyword::skipScope(scanner);
      }
    }
    prevToken = nextToken;
  }
  return result;
}

std::optional<NetClass::ClassClass> NetClass::readClassClassScope(IJFlexScanner& scanner) {
  ClassClass result;
  Token prevToken;
  for (;;) {
    Token nextToken = scanner.nextToken();
    if (nextToken.isNull()) {
      logger::warn("ClassClass.read_scope: unexpected end of file at '" + scanner.getScopeIdentifier() + "'");
      return std::nullopt;
    }
    if (nextToken.is(Keyword::CLOSED_BRACKET)) {
      break;
    }
    if (prevToken.is(Keyword::OPEN_BRACKET)) {
      if (nextToken.is(Keyword::CLASSES)) {
        std::optional<std::vector<std::string>> classes = DsnFile::readStringListScope(scanner);
        if (!classes) throwJavaNullPointer("ClassClass.read_scope: classes");
        result.classNames.insert(result.classNames.end(), classes->begin(), classes->end());
      } else if (nextToken.is(Keyword::RULE)) {
        std::optional<std::list<RulePtr>> rules = Rule::readScope(scanner);
        if (!rules) throwJavaNullPointer("ClassClass.read_scope: rule");
        result.rules.insert(result.rules.end(), rules->begin(), rules->end());
      } else if (nextToken.is(Keyword::LAYER_RULE)) {
        std::optional<Rule::LayerRule> layerRule = Rule::readLayerRuleScope(scanner);
        if (!layerRule) throwJavaNullPointer("ClassClass.read_scope: layer rule");
        result.layerRules.push_back(std::move(*layerRule));
      }
    }
    prevToken = nextToken;
  }
  return result;
}

}  // namespace freerouting::io::specctra::parser
