#pragma once
// Port of app.freerouting.io.specctra.parser.Circuit: reads circuit scopes (length and meander
// constraints, use_via, use_layer).

#include "freerouting/io/specctra/parser/Rule.hpp"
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

class Circuit {
 public:
  struct MeanderDescriptorBuilder {
    std::optional<double> minAmplitude;
    std::optional<double> maxAmplitude;
    std::optional<double> spacing;
    std::optional<rules::CornerStyle> cornerStyle;
    std::optional<double> radiusPercentage;
    std::optional<bool> singleSided;
    std::optional<rules::MeanderPatternType> patternType;

    /// Reads a meander descriptor scope if token names one; false otherwise.
    bool readDescriptor(const Token& token, IJFlexScanner& scanner);
    bool hasAttributes() const {
      return maxAmplitude || minAmplitude || spacing || cornerStyle || radiusPercentage || singleSided ||
             patternType;
    }
    std::shared_ptr<Rule::MeanderRule> toMeanderRule() const {
      return std::make_shared<Rule::MeanderRule>(minAmplitude, maxAmplitude, spacing, cornerStyle,
                                                 radiusPercentage, singleSided, patternType);
    }
  };

  struct ReadScopeResult {
    double maxLength;
    double minLength;
    std::list<std::string> useVia;
    std::list<std::string> useLayer;
    std::optional<double> minAmplitude;
    std::optional<double> maxAmplitude;
    std::optional<double> spacing;
    std::optional<rules::CornerStyle> cornerStyle;
    std::optional<double> radiusPercentage;
    std::optional<bool> singleSided;
    std::optional<rules::MeanderPatternType> patternType;

    bool hasMeanderConstraint() const {
      return (maxAmplitude && *maxAmplitude > 0) || (spacing && *spacing > 0) || cornerStyle || singleSided;
    }
    /// nullopt where Java returns null.
    std::optional<rules::NetMeanderConstraint> toMeanderConstraint(rules::MeanderPatternType defaultType,
                                                                   const CoordinateTransform* transform) const;
    std::optional<rules::NetMeanderConstraint> toMeanderConstraint(const CoordinateTransform* transform) const {
      return toMeanderConstraint(rules::MeanderPatternType::SINGLE_TRACK, transform);
    }
  };

  struct LengthMatchingRule {
    double maxLength;
    double minLength;
  };

  struct AmplitudeRule {
    double maxAmplitude;
    double minAmplitude;
  };

  /// nullopt where Java returns null.
  static std::optional<ReadScopeResult> readScope(IJFlexScanner& scanner);
  static std::optional<LengthMatchingRule> readLengthScope(IJFlexScanner& scanner);
  /// Java Circuit.parseDouble(Object): Double, Integer or a parsable String; nullopt otherwise.
  static std::optional<double> parseDouble(const Token& token);
  static std::optional<AmplitudeRule> readLengthAmplitudeScope(IJFlexScanner& scanner);
  static std::optional<double> readNumberScope(IJFlexScanner& scanner);
  static std::optional<std::string> readStringScope(IJFlexScanner& scanner);
  static std::optional<bool> readBooleanScope(IJFlexScanner& scanner);
  static void readMeanderPatternScopeInto(IJFlexScanner& scanner, MeanderDescriptorBuilder& builder);
  static void skipToClosedBracket(IJFlexScanner& scanner);

  Circuit() = delete;
};

}  // namespace freerouting::io::specctra::parser
