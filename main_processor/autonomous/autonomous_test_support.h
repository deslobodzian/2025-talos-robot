#pragma once

#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <filesystem>
#include <numbers>
#include <optional>
#include <string>

#include "autonomous/autonomous.h"
#include "superstructure/topics.h"
#include "talOS/devices/testing.h"
#include "talOS/node/testing.h"
#include "talOS/process/runfile_test_support.h"

namespace autonomous {

inline constexpr double kFieldLengthM = 17.548;
inline constexpr double kFieldWidthM = 8.052;
inline constexpr double kStartXM = 7.15;
inline constexpr double kStartYM = 4.026;
inline constexpr double kStartYawRad = std::numbers::pi;
inline constexpr std::chrono::milliseconds kDefaultEjectDuration{450};

std::string Runfile(const char *env);

void PublishPose(talos::testing::Sim &sim, double x = kStartXM,
                 double y = kStartYM, double yaw = kStartYawRad,
                 bool valid = true, bool localized = true, double vx_mps = 0.0,
                 std::optional<talos::Time> sample = std::nullopt);

void PublishSuperstructure(talos::testing::Sim &sim,
                           superstructure::SuperstructureGoal goal,
                           bool at_goal, bool has_coral = false,
                           bool has_algae = false,
                           bool has_funnel_coral = false, bool enabled = true);

class AutonomousTest : public ::testing::Test {
protected:
  talos::testing::Sim sim{Runfile("TALOS_TEST_CONFIG")};
  Autonomous &coordinator = sim.add<Autonomous>("autonomous");
  talos::testing::SimHardware hw{sim};
  std::uint16_t match_number_{0};

  void SetUp() override;
  void Mode(unsigned flags, bool red = false);
  void Pov(int angle, unsigned flags = 0);
  std::uint8_t Routine();
  void Select(unsigned index);

  void Pose(double x = kStartXM, double y = kStartYM, double yaw = kStartYawRad,
            bool valid = true, bool localized = true, double vx_mps = 0.0,
            std::optional<talos::Time> sample = std::nullopt);
  void StartPose(bool red = false, double yaw_offset = 0.0);
  void Super(superstructure::SuperstructureGoal goal, bool at_goal,
             bool has_coral = false, bool has_algae = false,
             bool has_funnel_coral = false, bool enabled = true);
  AutonomousStatus Status();
  autonomous::Phase Phase();

  template <class M> talos::TargetEnvelope<M> Lane(const char *name) {
    auto result = sim.latest<talos::TargetEnvelope<M>>(std::string{"/"} + name +
                                                       "/target/auto");
    EXPECT_TRUE(result.has_value());
    return result.value_or(talos::TargetEnvelope<M>{});
  }

  void ExpectReleased();
  drivetrain::ChassisTarget Drive();
  superstructure::SuperstructureTarget SuperCmd();
};

class Life {
public:
  Life(const std::filesystem::path &output, const char *session);

  void Mode(unsigned flags, std::uint16_t match_number = 0, bool red = false);
  void Step(talos::Duration dt);
  void Pose(double x = kStartXM, double y = kStartYM,
            double yaw = kStartYawRad);
  void Super(superstructure::SuperstructureGoal goal, bool at_goal,
             bool has_coral = false);
  autonomous::Phase Phase() const;
  bool AnyLaneActive() const;
  talos::TargetEnvelope<superstructure::SuperstructureTarget> SuperLane() const;

private:
  static talos::testing::Sim Make(const std::filesystem::path &session);

  talos::testing::Sim sim_;
  talos::testing::SimHardware hw_;
};

} // namespace autonomous
