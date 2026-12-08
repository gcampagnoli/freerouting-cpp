#pragma once
// Port of app.freerouting.rules.NetMeanderConstraint

#include "freerouting/rules/CornerStyle.hpp"
#include "freerouting/rules/MeanderPatternType.hpp"

#include <optional>

namespace freerouting::io {
class CoordinateTransform;
}

namespace freerouting::rules {

/// Meander (length tuning) parameters of a net, in board units.
class NetMeanderConstraint {
 public:
  static constexpr double DEFAULT_MIN_AMPLITUDE_MM = 0.2;
  static constexpr double DEFAULT_MAX_AMPLITUDE_MM = 1.0;
  static constexpr double DEFAULT_SPACING_SINGLE_TRACK_MM = 0.6;
  static constexpr double DEFAULT_SPACING_DIFF_PAIR_MM = 1.0;
  static constexpr double DEFAULT_SPACING_DIFF_PAIR_SKEW_MM = 0.6;
  static constexpr CornerStyle DEFAULT_CORNER_STYLE = CornerStyle::FILLET;
  static constexpr double DEFAULT_RADIUS_PERCENTAGE = 80.0;
  static constexpr bool DEFAULT_SINGLE_SIDED = false;

  static NetMeanderConstraint UNCONSTRAINED() {
    return {0.0, 0.0, 0.0, DEFAULT_CORNER_STYLE, DEFAULT_RADIUS_PERCENTAGE, DEFAULT_SINGLE_SIDED};
  }

  /// Negative values are clamped to 0, radiusPercentage to [0, 100].
  NetMeanderConstraint(double minAmplitude, double maxAmplitude, double spacing,
                       CornerStyle cornerStyle, double radiusPercentage, bool singleSided);

  static NetMeanderConstraint ofMm(double minAmpMm, double maxAmpMm, double spacingMm,
                                   CornerStyle cornerStyle, double radiusPercentage,
                                   bool singleSided, double mmToBoardScale);
  static NetMeanderConstraint createDefaultPreset(MeanderPatternType type, double mmToBoardScale);
  /// Builds a constraint from optional DSN values, falling back to fallback (or UNCONSTRAINED).
  static NetMeanderConstraint fromDsn(std::optional<double> minAmp, std::optional<double> maxAmp,
                                      std::optional<double> spacing,
                                      std::optional<CornerStyle> cornerStyle,
                                      std::optional<double> radiusPct,
                                      std::optional<bool> singleSided,
                                      const io::CoordinateTransform* transform,
                                      const NetMeanderConstraint* fallback);

  double minAmplitude() const { return minAmplitude_; }
  double maxAmplitude() const { return maxAmplitude_; }
  double spacing() const { return spacing_; }
  CornerStyle cornerStyle() const { return cornerStyle_; }
  double radiusPercentage() const { return radiusPercentage_; }
  bool singleSided() const { return singleSided_; }

  bool hasAmplitude() const { return maxAmplitude_ > 0.0; }
  bool hasSpacing() const { return spacing_ > 0.0; }
  bool isConstrained() const { return hasAmplitude() || hasSpacing(); }
  bool isValid() const { return !(maxAmplitude_ > 0.0 && minAmplitude_ > maxAmplitude_); }

  NetMeanderConstraint withAmplitude(double newMin, double newMax) const {
    return {newMin, newMax, spacing_, cornerStyle_, radiusPercentage_, singleSided_};
  }
  NetMeanderConstraint withSpacing(double newSpacing) const {
    return {minAmplitude_, maxAmplitude_, newSpacing, cornerStyle_, radiusPercentage_, singleSided_};
  }
  NetMeanderConstraint withCornerStyle(CornerStyle newStyle) const {
    return {minAmplitude_, maxAmplitude_, spacing_, newStyle, radiusPercentage_, singleSided_};
  }
  NetMeanderConstraint withRadiusPercentage(double newRadius) const {
    return {minAmplitude_, maxAmplitude_, spacing_, cornerStyle_, newRadius, singleSided_};
  }
  NetMeanderConstraint withSingleSided(bool newSingleSided) const {
    return {minAmplitude_, maxAmplitude_, spacing_, cornerStyle_, radiusPercentage_, newSingleSided};
  }

  bool operator==(const NetMeanderConstraint&) const = default;

 private:
  double minAmplitude_;
  double maxAmplitude_;
  double spacing_;
  CornerStyle cornerStyle_;
  double radiusPercentage_;
  bool singleSided_;
};

}  // namespace freerouting::rules
