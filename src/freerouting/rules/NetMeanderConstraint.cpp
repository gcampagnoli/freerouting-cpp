// Port of app.freerouting.rules.NetMeanderConstraint
#include "freerouting/rules/NetMeanderConstraint.hpp"

#include "freerouting/io/CoordinateTransform.hpp"

namespace freerouting::rules {

NetMeanderConstraint::NetMeanderConstraint(double minAmplitude, double maxAmplitude,
                                           double spacing, CornerStyle cornerStyle,
                                           double radiusPercentage, bool singleSided)
    : minAmplitude_(minAmplitude < 0.0 ? 0.0 : minAmplitude),
      maxAmplitude_(maxAmplitude < 0.0 ? 0.0 : maxAmplitude),
      spacing_(spacing < 0.0 ? 0.0 : spacing),
      cornerStyle_(cornerStyle),
      radiusPercentage_(radiusPercentage < 0.0     ? 0.0
                        : radiusPercentage > 100.0 ? 100.0
                                                   : radiusPercentage),
      singleSided_(singleSided) {}

NetMeanderConstraint NetMeanderConstraint::ofMm(double minAmpMm, double maxAmpMm, double spacingMm,
                                                CornerStyle cornerStyle, double radiusPercentage,
                                                bool singleSided, double mmToBoardScale) {
  double scale = (mmToBoardScale > 0) ? mmToBoardScale : 1.0;
  return {minAmpMm * scale, maxAmpMm * scale, spacingMm * scale,
          cornerStyle,      radiusPercentage, singleSided};
}

NetMeanderConstraint NetMeanderConstraint::createDefaultPreset(MeanderPatternType type,
                                                               double mmToBoardScale) {
  double spacingMm = DEFAULT_SPACING_SINGLE_TRACK_MM;
  switch (type) {
    case MeanderPatternType::DIFF_PAIR: spacingMm = DEFAULT_SPACING_DIFF_PAIR_MM; break;
    case MeanderPatternType::DIFF_PAIR_SKEW: spacingMm = DEFAULT_SPACING_DIFF_PAIR_SKEW_MM; break;
    case MeanderPatternType::SINGLE_TRACK: spacingMm = DEFAULT_SPACING_SINGLE_TRACK_MM; break;
  }
  return ofMm(DEFAULT_MIN_AMPLITUDE_MM, DEFAULT_MAX_AMPLITUDE_MM, spacingMm, DEFAULT_CORNER_STYLE,
              DEFAULT_RADIUS_PERCENTAGE, DEFAULT_SINGLE_SIDED, mmToBoardScale);
}

NetMeanderConstraint NetMeanderConstraint::fromDsn(
    std::optional<double> minAmp, std::optional<double> maxAmp, std::optional<double> spacing,
    std::optional<CornerStyle> cornerStyle, std::optional<double> radiusPct,
    std::optional<bool> singleSided, const io::CoordinateTransform* transform,
    const NetMeanderConstraint* fallback) {
  NetMeanderConstraint base = (fallback != nullptr) ? *fallback : UNCONSTRAINED();
  auto toBoard = [transform](double v) {
    return (transform != nullptr) ? transform->dsnToBoard(v) : v;
  };
  double resolvedMax = (maxAmp && *maxAmp >= 0) ? toBoard(*maxAmp) : base.maxAmplitude();
  double resolvedMin = (minAmp && *minAmp >= 0) ? toBoard(*minAmp) : base.minAmplitude();
  if (resolvedMax > 0 && resolvedMin > resolvedMax) std::swap(resolvedMin, resolvedMax);
  double resolvedSpacing = (spacing && *spacing >= 0) ? toBoard(*spacing) : base.spacing();
  CornerStyle resolvedCorner = cornerStyle ? *cornerStyle : base.cornerStyle();
  double resolvedRadius = (radiusPct && *radiusPct >= 0) ? *radiusPct : base.radiusPercentage();
  bool resolvedSingleSided = singleSided ? *singleSided : base.singleSided();
  return {resolvedMin,    resolvedMax,    resolvedSpacing,
          resolvedCorner, resolvedRadius, resolvedSingleSided};
}

}  // namespace freerouting::rules
