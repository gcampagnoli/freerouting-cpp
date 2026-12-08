#include "freerouting/io/specctra/parser/Rule.hpp"

#include "freerouting/io/specctra/parser/Circuit.hpp"
#include "freerouting/io/specctra/parser/DsnFile.hpp"
#include "freerouting/io/specctra/parser/Keyword.hpp"
#include "freerouting/io/specctra/parser/ScopeKeyword.hpp"
#include "freerouting/java_compat.hpp"
#include "freerouting/logger/FRLogger.hpp"

namespace freerouting::io::specctra::parser {

using logger = freerouting::logger::FRLogger;

namespace {
std::string at(const IJFlexScanner& scanner) { return " at '" + scanner.getScopeIdentifier() + "'"; }

/// Java auto-unboxing of the Double returned by nextDouble().
double unboxedNextDouble(IJFlexScanner& scanner, const char* where) {
  std::optional<double> value = scanner.nextDouble();
  if (!value) throwJavaNullPointer(where);
  return *value;
}
}  // namespace

std::optional<std::list<RulePtr>> Rule::readScope(IJFlexScanner& scanner) {
  std::list<RulePtr> result;
  Token currentToken;
  Circuit::MeanderDescriptorBuilder meanderBuilder;
  for (;;) {
    Token prevToken = currentToken;
    currentToken = scanner.nextToken();
    if (currentToken.isNull()) {
      logger::warn("Rule.read_scope: unexpected end of file" + at(scanner));
      return std::nullopt;
    }
    if (currentToken.is(Keyword::CLOSED_BRACKET)) {
      break;
    }
    if (prevToken.is(Keyword::OPEN_BRACKET)) {
      RulePtr currentRule;
      if (meanderBuilder.readDescriptor(currentToken, scanner)) {
        // handled
      } else if (currentToken.is(Keyword::WIDTH)) {
        currentRule = readWidthRule(scanner);
      } else if (currentToken.is(Keyword::CLEARANCE)) {
        currentRule = readClearanceRule(scanner);
      } else if (currentToken.is(Keyword::LENGTH)) {
        std::optional<Circuit::LengthMatchingRule> lengthResult = Circuit::readLengthScope(scanner);
        if (lengthResult) {
          currentRule = std::make_shared<LengthRule>(lengthResult->maxLength, lengthResult->minLength);
        }
      } else {
        ScopeKeyword::skipScope(scanner);
      }
      if (currentRule != nullptr) {
        result.push_back(currentRule);
      }
    }
  }
  if (meanderBuilder.hasAttributes()) {
    result.push_back(meanderBuilder.toMeanderRule());
  }
  return result;
}

std::optional<Rule::LayerRule> Rule::readLayerRuleScope(IJFlexScanner& scanner) {
  LayerRule result;
  for (;;) {
    scanner.yybegin(SpecctraDsnStreamReader::LAYER_NAME);
    Token nextToken = scanner.nextToken();
    if (nextToken.is(Keyword::OPEN_BRACKET)) {
      break;
    }
    if (!nextToken.isString()) {
      logger::warn("Rule.read_layer_rule_scope: string expected" + at(scanner));
      return std::nullopt;
    }
    result.layerNames.push_back(nextToken.string());
  }
  for (;;) {
    Token nextToken = scanner.nextToken();
    if (nextToken.is(Keyword::CLOSED_BRACKET)) {
      break;
    }
    if (!nextToken.is(Keyword::RULE)) {
      logger::warn("Rule.read_layer_rule_scope: rule expected" + at(scanner));
      return std::nullopt;
    }
    std::optional<std::list<RulePtr>> rules = readScope(scanner);
    if (!rules) throwJavaNullPointer("Rule.read_layer_rule_scope");
    result.rules.insert(result.rules.end(), rules->begin(), rules->end());
  }
  return result;
}

std::shared_ptr<Rule::WidthRule> Rule::readWidthRule(IJFlexScanner& scanner) {
  double value = unboxedNextDouble(scanner, "Rule.read_width_rule");
  if (!scanner.nextClosingBracket()) {
    return nullptr;
  }
  return std::make_shared<WidthRule>(value);
}

std::shared_ptr<Rule::ClearanceRule> Rule::readClearanceRule(IJFlexScanner& scanner) {
  double value = unboxedNextDouble(scanner, "Rule.read_clearance_rule");
  std::list<std::string> classPairs;
  Token nextToken = scanner.nextToken();
  if (!nextToken.is(Keyword::CLOSED_BRACKET)) {
    if (!nextToken.is(Keyword::OPEN_BRACKET)) {
      logger::warn("Rule.read_clearance_rule: ( expected" + at(scanner));
      return nullptr;
    }
    nextToken = scanner.nextToken();
    if (!nextToken.is(Keyword::TYPE)) {
      logger::warn("Rule.read_clearance_rule: type expected" + at(scanner));
      return nullptr;
    }
    for (std::string& pair : scanner.nextStringList(DsnFile::CLASS_CLEARANCE_SEPARATOR)) {
      classPairs.push_back(std::move(pair));
    }
    if (!scanner.nextClosingBracket()) {
      logger::warn("Rule.read_clearance_rule: closing bracket expected" + at(scanner));
      return nullptr;
    }
    if (!scanner.nextClosingBracket()) {
      logger::warn("Rule.read_clearance_rule: closing bracket expected" + at(scanner));
      return nullptr;
    }
  }
  return std::make_shared<ClearanceRule>(value, std::move(classPairs));
}

rules::NetMeanderConstraint Rule::MeanderRule::applyTo(const rules::NetMeanderConstraint* existing,
                                                       const CoordinateTransform* transform) const {
  std::optional<rules::NetMeanderConstraint> preset;
  if (existing == nullptr) {
    preset = rules::NetMeanderConstraint::createDefaultPreset(
        patternType ? *patternType : rules::MeanderPatternType::SINGLE_TRACK, 1.0);
    existing = &*preset;
  }
  return rules::NetMeanderConstraint::fromDsn(minAmplitude, maxAmplitude, spacing, cornerStyle, radiusPercentage,
                                              singleSided, transform, existing);
}

rules::NetMeanderConstraint Rule::MeanderRule::toMeanderConstraint(rules::MeanderPatternType defaultType,
                                                                   const CoordinateTransform* transform) const {
  rules::MeanderPatternType type = patternType ? *patternType : defaultType;
  rules::NetMeanderConstraint preset = rules::NetMeanderConstraint::createDefaultPreset(type, 1.0);
  return rules::NetMeanderConstraint::fromDsn(minAmplitude, maxAmplitude, spacing, cornerStyle, radiusPercentage,
                                              singleSided, transform, &preset);
}

}  // namespace freerouting::io::specctra::parser
