#include "freerouting/io/specctra/parser/Circuit.hpp"

#include "freerouting/io/specctra/parser/DsnFile.hpp"
#include "freerouting/io/specctra/parser/Keyword.hpp"
#include "freerouting/io/specctra/parser/ScopeKeyword.hpp"
#include "freerouting/io/specctra/parser/Shape.hpp"
#include "freerouting/io/specctra/parser/Structure.hpp"
#include "freerouting/java_compat.hpp"
#include "freerouting/java_string.hpp"
#include "freerouting/logger/FRLogger.hpp"

namespace freerouting::io::specctra::parser {

using logger = freerouting::logger::FRLogger;

namespace {
std::string at(const IJFlexScanner& scanner) { return " at '" + scanner.getScopeIdentifier() + "'"; }
}  // namespace

std::optional<Circuit::ReadScopeResult> Circuit::readScope(IJFlexScanner& scanner) {
  Token nextToken;
  ReadScopeResult result{0, 0, {}, {}, {}, {}, {}, {}, {}, {}, {}};
  MeanderDescriptorBuilder meanderBuilder;
  for (;;) {
    Token prevToken = nextToken;
    nextToken = scanner.nextToken();
    if (nextToken.isNull()) {
      logger::warn("Circuit.read_scope: unexpected end of file" + at(scanner));
      return std::nullopt;
    }
    if (nextToken.is(Keyword::CLOSED_BRACKET)) {
      break;
    }
    if (prevToken.is(Keyword::OPEN_BRACKET)) {
      if (meanderBuilder.readDescriptor(nextToken, scanner)) {
        // handled
      } else if (Keyword::matches(nextToken, Keyword::LENGTH)) {
        std::optional<LengthMatchingRule> lengthRule = readLengthScope(scanner);
        if (lengthRule) {
          result.minLength = lengthRule->minLength;
          result.maxLength = lengthRule->maxLength;
        }
      } else if (nextToken.is(Keyword::USE_VIA)) {
        std::optional<std::list<std::string>> vias = Structure::readViaPadstacks(scanner);
        if (!vias) throwJavaNullPointer("Circuit.read_scope: use_via");
        result.useVia.insert(result.useVia.end(), vias->begin(), vias->end());
      } else if (nextToken.is(Keyword::USE_LAYER)) {
        std::optional<std::vector<std::string>> layers = DsnFile::readStringListScope(scanner);
        if (!layers) throwJavaNullPointer("Circuit.read_scope: use_layer");
        result.useLayer.insert(result.useLayer.end(), layers->begin(), layers->end());
      } else {
        ScopeKeyword::skipScope(scanner);
      }
    }
  }
  result.minAmplitude = meanderBuilder.minAmplitude;
  result.maxAmplitude = meanderBuilder.maxAmplitude;
  result.spacing = meanderBuilder.spacing;
  result.cornerStyle = meanderBuilder.cornerStyle;
  result.radiusPercentage = meanderBuilder.radiusPercentage;
  result.singleSided = meanderBuilder.singleSided;
  result.patternType = meanderBuilder.patternType;
  return result;
}

std::optional<Circuit::LengthMatchingRule> Circuit::readLengthScope(IJFlexScanner& scanner) {
  double maxLength = -1;
  double minLength = 0;
  Token nextToken = scanner.nextToken();
  if (!tokenToDoubleOrInteger(nextToken, maxLength)) {
    logger::warn("Circuit.read_length_scope: number expected" + at(scanner));
    return std::nullopt;
  }
  bool minLengthRead = false;
  for (;;) {
    Token prevToken = nextToken;
    nextToken = scanner.nextToken();
    if (nextToken.isNull()) {
      logger::warn("Circuit.read_length_scope: unexpected end of file" + at(scanner));
      return std::nullopt;
    }
    if (nextToken.is(Keyword::CLOSED_BRACKET)) {
      break;
    }
    if (!minLengthRead && !prevToken.is(Keyword::OPEN_BRACKET)) {
      if (tokenToDoubleOrInteger(nextToken, minLength)) {
        minLengthRead = true;
        continue;
      }
    }
    if (prevToken.is(Keyword::OPEN_BRACKET)) {
      ScopeKeyword::skipScope(scanner);
    }
  }
  return LengthMatchingRule{maxLength, minLength};
}

std::optional<double> Circuit::parseDouble(const Token& token) {
  double value = 0;
  if (tokenToDoubleOrInteger(token, value)) {
    return value;
  }
  if (token.isString()) {
    return javaParseDouble(token.string());
  }
  return std::nullopt;
}

std::optional<Circuit::AmplitudeRule> Circuit::readLengthAmplitudeScope(IJFlexScanner& scanner) {
  double maxAmp = -1;
  double minAmp = 0;
  Token nextToken = scanner.nextToken();
  std::optional<double> parsedMax = parseDouble(nextToken);
  if (!parsedMax) {
    logger::warn("Circuit.read_length_amplitude: number expected" + at(scanner));
    skipToClosedBracket(scanner);
    return std::nullopt;
  }
  maxAmp = *parsedMax;
  bool minRead = false;
  for (;;) {
    Token prevToken = nextToken;
    nextToken = scanner.nextToken();
    if (nextToken.isNull() || nextToken.is(Keyword::CLOSED_BRACKET)) {
      break;
    }
    if (!minRead && !prevToken.is(Keyword::OPEN_BRACKET)) {
      std::optional<double> parsedMin = parseDouble(nextToken);
      if (parsedMin) {
        minAmp = *parsedMin;
        minRead = true;
        continue;
      }
    }
    if (prevToken.is(Keyword::OPEN_BRACKET)) {
      ScopeKeyword::skipScope(scanner);
    }
  }
  if (maxAmp > 0 && minAmp > 0 && minAmp > maxAmp) {
    std::swap(minAmp, maxAmp);
  }
  return AmplitudeRule{maxAmp, minAmp};
}

std::optional<double> Circuit::readNumberScope(IJFlexScanner& scanner) {
  Token nextToken = scanner.nextToken();
  std::optional<double> result = parseDouble(nextToken);
  if (!result) {
    logger::warn("Circuit.read_number_scope: number expected" + at(scanner));
  }
  skipToClosedBracket(scanner);
  return result;
}

std::optional<std::string> Circuit::readStringScope(IJFlexScanner& scanner) {
  Token nextToken = scanner.nextToken();
  std::optional<std::string> result;
  if (nextToken.isString()) {
    result = nextToken.string();
  } else if (nextToken.isKeyword()) {
    result = nextToken.keyword()->getName();
  }
  skipToClosedBracket(scanner);
  return result;
}

std::optional<bool> Circuit::readBooleanScope(IJFlexScanner& scanner) {
  std::optional<std::string> str = readStringScope(scanner);
  if (!str) {
    return std::nullopt;
  }
  return javaEqualsIgnoreCase(*str, "on") || javaEqualsIgnoreCase(*str, "true") ||
         javaEqualsIgnoreCase(*str, "yes") || javaEqualsIgnoreCase(*str, "1");
}

void Circuit::readMeanderPatternScopeInto(IJFlexScanner& scanner, MeanderDescriptorBuilder& builder) {
  Token nextToken;
  for (;;) {
    Token prevToken = nextToken;
    nextToken = scanner.nextToken();
    if (nextToken.isNull() || nextToken.is(Keyword::CLOSED_BRACKET)) {
      break;
    }
    if (prevToken.is(Keyword::OPEN_BRACKET)) {
      if (Keyword::matches(nextToken, Keyword::TYPE) || Keyword::matches(nextToken, Keyword::PATTERN_TYPE)) {
        std::optional<std::string> typeStr = readStringScope(scanner);
        if (typeStr) {
          builder.patternType = rules::parseMeanderPatternType(*typeStr);
        }
      } else if (!builder.readDescriptor(nextToken, scanner)) {
        ScopeKeyword::skipScope(scanner);
      }
    }
  }
}

void Circuit::skipToClosedBracket(IJFlexScanner& scanner) {
  for (;;) {
    Token token = scanner.nextToken();
    if (token.isNull() || token.is(Keyword::CLOSED_BRACKET)) {
      break;
    }
    if (token.is(Keyword::OPEN_BRACKET)) {
      ScopeKeyword::skipScope(scanner);
    }
  }
}

bool Circuit::MeanderDescriptorBuilder::readDescriptor(const Token& token, IJFlexScanner& scanner) {
  if (Keyword::matches(token, Keyword::LENGTH_AMPLITUDE)) {
    std::optional<AmplitudeRule> amp = readLengthAmplitudeScope(scanner);
    if (amp) {
      maxAmplitude = amp->maxAmplitude;
      minAmplitude = amp->minAmplitude;
    }
    return true;
  }
  if (Keyword::matches(token, Keyword::LENGTH_GAP)) {
    std::optional<double> gap = readNumberScope(scanner);
    if (gap) spacing = gap;
    return true;
  }
  if (Keyword::matches(token, Keyword::CORNER_STYLE)) {
    std::optional<std::string> styleStr = readStringScope(scanner);
    if (styleStr) cornerStyle = rules::parseCornerStyle(*styleStr);
    return true;
  }
  if (Keyword::matches(token, Keyword::RADIUS)) {
    std::optional<double> rad = readNumberScope(scanner);
    if (rad) radiusPercentage = rad;
    return true;
  }
  if (Keyword::matches(token, Keyword::SINGLE_SIDED)) {
    std::optional<bool> ss = readBooleanScope(scanner);
    if (ss) singleSided = ss;
    return true;
  }
  if (Keyword::matches(token, Keyword::MEANDER_PATTERN)) {
    readMeanderPatternScopeInto(scanner, *this);
    return true;
  }
  return false;
}

std::optional<rules::NetMeanderConstraint> Circuit::ReadScopeResult::toMeanderConstraint(
    rules::MeanderPatternType defaultType, const CoordinateTransform* transform) const {
  if (!hasMeanderConstraint()) {
    return std::nullopt;
  }
  rules::MeanderPatternType type = patternType ? *patternType : defaultType;
  rules::NetMeanderConstraint preset = rules::NetMeanderConstraint::createDefaultPreset(type, 1.0);
  return rules::NetMeanderConstraint::fromDsn(minAmplitude, maxAmplitude, spacing, cornerStyle, radiusPercentage,
                                              singleSided, transform, &preset);
}

}  // namespace freerouting::io::specctra::parser
