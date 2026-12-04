#include "karto_dora/localization_innovation_recovery.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <string>

namespace {

using karto_dora::LocalizationInnovationRecovery;
using karto_dora::LocalizationRecoveryAction;
using karto_dora::Pose2d;

void Require(bool condition, const std::string &message) {
  if (!condition) {
    std::cerr << "FAIL: " << message << '\n';
    std::exit(1);
  }
}

void RequireNear(double actual, double expected, double tolerance,
                 const std::string &message) {
  Require(std::abs(actual - expected) <= tolerance, message);
}

}  // namespace

int main() {
  const double degree = M_PI / 180.0;
  const Pose2d rotating_reference{2.0368, 0.3585, -88.37 * degree};
  const Pose2d rotating_raw_match{2.0363, 0.4061, -77.80 * degree};
  const Pose2d rotating_fused_match{2.0363, 0.4061, -88.37 * degree};
  const auto rotating_gate_candidate =
      karto_dora::SelectInnovationCandidate(
          rotating_raw_match, rotating_fused_match, true);
  RequireNear(rotating_gate_candidate.x, rotating_raw_match.x, 1e-12,
              "rotation gate must retain raw laser x correction");
  RequireNear(rotating_gate_candidate.y, rotating_raw_match.y, 1e-12,
              "rotation gate must retain raw laser y correction");
  RequireNear(rotating_gate_candidate.yaw, rotating_fused_match.yaw, 1e-12,
              "rotation gate must use fused continuous yaw");

  const Pose2d reference{0.0, 0.0, 0.0};
  LocalizationInnovationRecovery recovery(0.05, 8.0 * M_PI / 180.0, 0.02);

  auto nominal = recovery.Evaluate(reference, {0.04, 0.0, 0.01}, 0.99);
  Require(nominal.action == LocalizationRecoveryAction::Accept,
          "nominal correction should be accepted immediately");
  RequireNear(nominal.pose.x, 0.04, 1e-12,
              "nominal correction should preserve the matched pose");

  auto moderate = recovery.Evaluate(reference, {0.08, 0.0, 0.01}, 0.99);
  Require(moderate.action == LocalizationRecoveryAction::Pending,
          "correction outside the nominal gate must require consistency");

  recovery.Reset();

  auto large_once = recovery.Evaluate(reference, {0.50, 0.0, 0.0}, 0.99);
  Require(large_once.action == LocalizationRecoveryAction::Pending,
          "one large candidate must not be accepted");

  auto large_twice = recovery.Evaluate(reference, {0.48, 0.01, 0.01}, 0.99);
  Require(large_twice.action == LocalizationRecoveryAction::Pending,
          "two consistent large candidates must remain pending");

  auto large_three = recovery.Evaluate(reference, {0.49, -0.01, 0.0}, 0.99);
  Require(large_three.action == LocalizationRecoveryAction::AcceptConfirmed,
          "three consistent large candidates should confirm recovery");
  RequireNear(large_three.pose.x, 0.15, 1e-12,
              "confirmed recovery must still be bounded to 15 cm");

  recovery.Reset();
  Require(recovery.Evaluate(reference, {0.50, 0.0, 0.0}, 0.99).action ==
              LocalizationRecoveryAction::Pending,
          "first large candidate should start confirmation");
  Require(recovery.Evaluate(reference, {-0.50, 0.0, 0.0}, 0.99).action ==
              LocalizationRecoveryAction::Pending,
          "inconsistent candidate should restart confirmation");
  Require(recovery.Evaluate(reference, {-0.49, 0.0, 0.0}, 0.99).action ==
              LocalizationRecoveryAction::Pending,
          "only two candidates after restart must remain pending");

  recovery.Reset();
  auto weak_moderate = recovery.Evaluate(reference, {0.08, 0.0, 0.0}, 0.97);
  Require(weak_moderate.action == LocalizationRecoveryAction::Pending,
          "moderate correction without high confidence must not be accepted");

  recovery.Reset();
  auto below_minimum = recovery.Evaluate(reference, {0.50, 0.0, 0.0}, 0.01);
  Require(below_minimum.action == LocalizationRecoveryAction::Reject,
          "candidate below the configured minimum response must be rejected");

  recovery.Reset();
  Require(recovery.Evaluate(reference, {0.50, 0.0, 0.0}, 0.03).action ==
              LocalizationRecoveryAction::Pending,
          "first finite-FOV candidate must start confirmation");
  Require(recovery.Evaluate(reference, {0.49, 0.01, 0.0}, 0.03).action ==
              LocalizationRecoveryAction::Pending,
          "second finite-FOV candidate must remain pending");
  const auto finite_fov_confirmed =
      recovery.Evaluate(reference, {0.50, -0.01, 0.0}, 0.03);
  Require(finite_fov_confirmed.action ==
              LocalizationRecoveryAction::AcceptConfirmed,
          "three consistent candidates above the configured minimum must confirm");

  std::cout << "localization innovation recovery test passed\n";
  return 0;
}
