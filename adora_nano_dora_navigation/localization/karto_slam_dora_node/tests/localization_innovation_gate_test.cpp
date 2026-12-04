#include "karto_dora/localization_innovation_gate.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <optional>

namespace {

void Require(bool condition, const char *message) {
  if (!condition) {
    std::cerr << "FAIL: " << message << '\n';
    std::exit(1);
  }
}

}  // namespace

int main() {
  const karto_dora::LocalizationInnovationGate gate(0.05, 8.0 * M_PI / 180.0);

  const auto nominal = gate.Evaluate(
      karto_dora::Pose2d{1.0, 2.0, 0.20},
      karto_dora::Pose2d{1.03, 2.02, 0.25});
  Require(nominal.accepted, "a small laser correction was rejected");

  const auto observed_failure = gate.Evaluate(
      karto_dora::Pose2d{0.57, 0.03, 98.4 * M_PI / 180.0},
      karto_dora::Pose2d{0.75, 0.08, 67.6 * M_PI / 180.0});
  Require(!observed_failure.accepted,
          "the observed 18 cm / 31 degree false match was accepted");
  Require(observed_failure.translation > 0.18,
          "translation innovation was not measured");
  Require(observed_failure.rotation > 30.0 * M_PI / 180.0,
          "rotation innovation was not measured");

  const auto wrapped = gate.Evaluate(
      karto_dora::Pose2d{0.0, 0.0, 179.0 * M_PI / 180.0},
      karto_dora::Pose2d{0.0, 0.0, -179.0 * M_PI / 180.0});
  Require(wrapped.accepted, "wrapped two-degree correction was rejected");

  const karto_dora::Pose2d initial_seed{2.0025, 0.3554, -1.3950};
  const auto reference = karto_dora::SelectLocalizationReference(
      std::nullopt, initial_seed);
  Require(reference.has_value(),
          "InitialPose seed was not used when prediction was unavailable");
  const auto false_relocalization = gate.Evaluate(
      *reference, karto_dora::Pose2d{2.8557, 0.3572, -1.3835});
  Require(!false_relocalization.accepted,
          "85 cm InitialPose false match bypassed the innovation gate");

  const auto relocalization_limits = karto_dora::SelectInnovationLimits(
      true, 0.05, 8.0 * M_PI / 180.0);
  const karto_dora::LocalizationInnovationGate relocalization_gate(
      relocalization_limits.maximum_translation,
      relocalization_limits.maximum_rotation);
  const auto recoverable_initial_error = relocalization_gate.Evaluate(
      karto_dora::Pose2d{3.54, -0.12, -0.12},
      karto_dora::Pose2d{3.56, 0.15, 0.04});
  Require(recoverable_initial_error.accepted,
          "a recoverable 27 cm / 9 degree InitialPose correction was rejected");
  const auto unsafe_initial_error = relocalization_gate.Evaluate(
      karto_dora::Pose2d{2.00, 0.35, -1.39},
      karto_dora::Pose2d{2.86, 0.36, -1.38});
  Require(!unsafe_initial_error.accepted,
          "an 86 cm InitialPose false match was accepted");

  const auto tracking_limits = karto_dora::SelectInnovationLimits(
      false, 0.05, 8.0 * M_PI / 180.0);
  Require(std::abs(tracking_limits.maximum_translation - 0.05) < 1e-12,
          "continuous localization translation gate was changed");
  Require(std::abs(tracking_limits.maximum_rotation - 8.0 * M_PI / 180.0) < 1e-12,
          "continuous localization rotation gate was changed");

  std::cout << "localization_innovation_gate_test PASS\n";
}
