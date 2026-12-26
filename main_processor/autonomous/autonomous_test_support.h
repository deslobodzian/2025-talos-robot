#pragma once

#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <numbers>
#include <optional>
#include <string>

#include "autonomous/autonomous.h"
#include "superstructure/topics.h"
#include "talOS/devices/testing.h"
#include "talOS/node/testing.h"
#include "talOS/process/runfile_test_support.h"

namespace autonomous {

// autonomous.toml's Blue poses, in the field frame (origin at the centre).
inline constexpr double kStartXM = 1.6241;
inline constexpr double kStartYM = 0.0;
inline constexpr double kStartYawRad = 0.0;
inline constexpr double kTaxiXM = 2.9741;
inline constexpr double kReefApproachXM = 2.5741;
inline constexpr double kReefScoreXM = 2.9072;
inline constexpr double kBranchAYM = 0.1643;
inline constexpr double kBranchBYM = -0.1643;
inline constexpr double kMarkYM = 1.8288;
inline constexpr double kMarkClearXM = 6.7549;
inline constexpr double kMarkBackoffXM = 7.2;
inline constexpr double kReefKlApproachXM = 5.2829;
inline constexpr double kReefKlApproachYM = 1.3996;
inline constexpr double kReefKlXM = 5.1163;
inline constexpr double kReefKlYM = 1.1111;
inline constexpr double kReefKlYawRad = -2.094395;
inline constexpr double kAlgaeApproachXM = 2.6913;
inline constexpr double kAlgaeXM = 2.9199;
inline constexpr double kProcessorXM = 2.7866;
inline constexpr double kProcessorApproachYM = 2.8759;
inline constexpr double kProcessorScoreYM = 3.5259;
inline constexpr double kProcessorYawRad = std::numbers::pi / 2.0;
inline constexpr std::chrono::milliseconds kAutoPeriod{5};
inline constexpr std::chrono::milliseconds kDsPeriod{20};
inline constexpr std::chrono::milliseconds kDefaultEjectDuration{450};
inline constexpr std::chrono::milliseconds kDefaultEjectTail{100};
inline constexpr std::chrono::milliseconds kDefaultProcessorEjectTail{260};

std::string Runfile(const char* env);

void PublishPose(talos::testing::Sim& sim, double x = kStartXM,
                 double y = kStartYM, double yaw = kStartYawRad,
                 bool valid = true, bool localized = true, double vx_mps = 0.0,
                 std::optional<talos::Time> sample = std::nullopt);

void PublishAttitude(talos::testing::Sim& sim, double pitch_rad);

void PublishSuperstructure(talos::testing::Sim& sim,
                           superstructure::SuperstructureGoal goal,
                           bool at_goal, bool has_coral = false,
                           bool has_algae = false, bool enabled = true,
                           double max_stable_accel_mps2 = 0.0);

class AutonomousTest : public ::testing::Test {
 protected:
  talos::testing::Sim sim{Runfile("TALOS_TEST_CONFIG")};
  Autonomous& coordinator = sim.add<Autonomous>("autonomous");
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
  // Drives autonomous.toml's Blue path `name`, mirrored for Red, until its step
  // ends; `at` sees the distance along it after each tick.
  void FollowPath(const std::string& name, bool red = false,
                  const std::function<void(double s_m)>& at = {});
  void Super(superstructure::SuperstructureGoal goal, bool at_goal,
             bool has_coral = false, bool has_algae = false,
             bool enabled = true, double max_stable_accel_mps2 = 0.0);
  AutonomousStatus Status();
  autonomous::Phase Phase();
  std::uint16_t StepIndex();
  // Rocks the chassis; each Pose() reports it.
  double pitch_rad_{0.0};

  template <class M>
  talos::TargetEnvelope<M> Lane(const char* name) {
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
  Life(const std::filesystem::path& output, const char* session);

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
  static talos::testing::Sim Make(const std::filesystem::path& session);

  talos::testing::Sim sim_;
  talos::testing::SimHardware hw_;
};

}  // namespace autonomous
