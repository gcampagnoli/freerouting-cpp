#pragma once
// Port of app.freerouting.io.specctra.parser.Rule: rules from the rule scopes of a DSN file.
// Deferred with the DSN writer: writeScope, writeLayerRule, writeDefaultRule,
// writeNonDefaultClearanceRules, writeNamedClearanceRules, writeItemClearanceClass.

#include "freerouting/io/specctra/parser/SpecctraDsnStreamReader.hpp"
#include "freerouting/rules/CornerStyle.hpp"
#include "freerouting/rules/MeanderPatternType.hpp"
#include "freerouting/rules/NetMeanderConstraint.hpp"

#include <list>
#include <memory>
#include <optional>
#include <string>

namespace freerouting::io {
class CoordinateTransform;
}

namespace freerouting::io::specctra::parser {

class Rule;
using RulePtr = std::shared_ptr<const Rule>;

class Rule {
 public:
  virtual ~Rule() = default;

  class WidthRule;
  class ClearanceRule;
  class LengthRule;
  class MeanderRule;
  struct LayerRule {
    std::list<std::string> layerNames;
    std::list<RulePtr> rules;
  };

  /// nullopt where Java returns null.
  static std::optional<std::list<RulePtr>> readScope(IJFlexScanner& scanner);
  static std::optional<LayerRule> readLayerRuleScope(IJFlexScanner& scanner);
  static std::shared_ptr<WidthRule> readWidthRule(IJFlexScanner& scanner);
  static std::shared_ptr<ClearanceRule> readClearanceRule(IJFlexScanner& scanner);
};

class Rule::WidthRule : public Rule {
 public:
  const double value;
  explicit WidthRule(double value) : value(value) {}
};

class Rule::ClearanceRule : public Rule {
 public:
  const double value;
  const std::list<std::string> clearanceClassPairs;
  ClearanceRule(double value, std::list<std::string> classPairs)
      : value(value), clearanceClassPairs(std::move(classPairs)) {}
};

class Rule::LengthRule : public Rule {
 public:
  const double maxLength;
  const double minLength;
  LengthRule(double maxLength, double minLength) : maxLength(maxLength), minLength(minLength) {}
};

class Rule::MeanderRule : public Rule {
 public:
  const std::optional<double> minAmplitude;
  const std::optional<double> maxAmplitude;
  const std::optional<double> spacing;
  const std::optional<rules::CornerStyle> cornerStyle;
  const std::optional<double> radiusPercentage;
  const std::optional<bool> singleSided;
  const std::optional<rules::MeanderPatternType> patternType;

  MeanderRule(std::optional<double> minAmplitude, std::optional<double> maxAmplitude,
              std::optional<double> spacing, std::optional<rules::CornerStyle> cornerStyle,
              std::optional<double> radiusPercentage, std::optional<bool> singleSided,
              std::optional<rules::MeanderPatternType> patternType)
      : minAmplitude(minAmplitude),
        maxAmplitude(maxAmplitude),
        spacing(spacing),
        cornerStyle(cornerStyle),
        radiusPercentage(radiusPercentage),
        singleSided(singleSided),
        patternType(patternType) {}

  /// existing may be nullptr.
  rules::NetMeanderConstraint applyTo(const rules::NetMeanderConstraint* existing,
                                      const CoordinateTransform* transform) const;
  rules::NetMeanderConstraint toMeanderConstraint(rules::MeanderPatternType defaultType,
                                                  const CoordinateTransform* transform) const;
  rules::NetMeanderConstraint toMeanderConstraint(const CoordinateTransform* transform) const {
    return toMeanderConstraint(rules::MeanderPatternType::SINGLE_TRACK, transform);
  }
};

}  // namespace freerouting::io::specctra::parser
