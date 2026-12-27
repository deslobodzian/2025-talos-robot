#include "autonomous/autonomous_test_support.h"

#include <algorithm>
#include <cmath>

#include "drivetrain/topics.h"
#include "frc/trajectory/spatial_path.h"
#include "talOS/configuration/config_parser.h"

namespace autonomous {
namespace {

using namespace std::chrono_literals;
namespace ds = talos::driver_station;

}  // namespace

std::string Runfile(const char* env) {
  return talos::testing::RunfileFromEnv(env);
}

void PublishPose(talos::testing::Sim& sim, double x, double y, double yaw,
                 bool valid, bool localized, double vx_mps,
                 std::optional<talos::Time> sample) {
  sim.publish(
      "/pose_estimator/state",
      geometry::PoseEstimate{
          static_cast<std::uint64_t>(sample.value_or(sim.now()).nanos()),
          geometry::Pose2d{x, y, yaw}, geometry::Twist2d{vx_mps, 0.0, 0.0},
          valid, localized, 0, 0});
}

void PublishAttitude(talos::testing::Sim& sim, double pitch_rad) {
  sim.publish(
      drivetrain::topics::kAttitude,
      world::ChassisAttitude{static_cast<std::uint64_t>(sim.now().nanos()),
                             /*roll_rad=*/0.0, pitch_rad, /*valid=*/true});
}

void PublishSuperstructure(talos::testing::Sim& sim,
                           superstructure::SuperstructureGoal goal,
                           bool at_goal, bool has_coral, bool has_algae,
                           bool enabled, double max_stable_accel_mps2) {
  sim.publish(superstructure::topics::kState,
              superstructure::SuperstructureState{
                  static_cast<std::uint64_t>(sim.now().nanos()),
                  goal,
                  at_goal ? goal : superstructure::SuperstructureGoal::STOW,
                  at_goal,
                  has_coral,
                  has_algae,
                  true,
                  enabled,
                  /*has_coral_horizontal=*/false,
                  max_stable_accel_mps2,
              });
}

void AutonomousTest::SetUp() { Mode(0); }

void AutonomousTest::Mode(unsigned flags, bool red) {
  auto packet = talos::testing::DsPacket(flags);
  packet.fms.alliance = red ? ds::Alliance::kRed : ds::Alliance::kBlue;
  packet.fms.match_number = match_number_;
  hw.set_driver_station(packet);
  sim.step(kDsPeriod);
}

void AutonomousTest::Pov(int angle, unsigned flags) {
  auto packet = talos::testing::DsPacket(flags);
  packet.fms.alliance = ds::Alliance::kBlue;
  packet.joysticks[0].connected = true;
  packet.joysticks[0].pov_count = 1;
  packet.joysticks[0].povs[0] = static_cast<std::int16_t>(angle);
  hw.set_driver_station(packet);
  sim.step(kDsPeriod);
}

std::uint8_t AutonomousTest::Routine() {
  return sim.latest<AutonomousState>(topics::kState)->routine_index();
}

void AutonomousTest::Select(unsigned index) {
  constexpr unsigned kRoutineCount = 6;
  Pov(-1);
  const unsigned steps = (index + kRoutineCount - Routine()) % kRoutineCount;
  for (unsigned i = 0; i < steps; ++i) {
    Pov(90);
    Pov(-1);
  }
  ASSERT_EQ(Routine(), index);
}

void AutonomousTest::Pose(double x, double y, double yaw, bool valid,
                          bool localized, double vx_mps,
                          std::optional<talos::Time> sample) {
  PublishPose(sim, x, y, yaw, valid, localized, vx_mps, sample);
  PublishAttitude(sim, pitch_rad_);
}

void AutonomousTest::StartPose(bool red, double yaw_offset) {
  if (red) {
    Pose(-kStartXM, -kStartYM, kStartYawRad - std::numbers::pi + yaw_offset);
  } else {
    Pose(kStartXM, kStartYM, kStartYawRad + yaw_offset);
  }
}

void AutonomousTest::FollowPath(const std::string& name, bool red,
                                const std::function<void(double s_m)>& at) {
  constexpr double kStepM = 0.05;
  constexpr int kMaxSettleTicks = 20;
  const auto config =
      talos::config::ParseRobotConfig(Runfile("TALOS_TEST_CONFIG"));
  const auto loaded = frc::trajectory::LoadSpatialPathFile(
      config.trajectories.at("autonomous").at(name));
  ASSERT_TRUE(loaded.ok()) << loaded.error;
  ASSERT_EQ(Phase(), autonomous::Phase::DRIVE);
  const std::uint16_t start_step = StepIndex();
  const double length_m = loaded.path.total_length_m();
  const int ticks = static_cast<int>(std::ceil(length_m / kStepM));
  bool advanced = false;
  for (int i = 0; i < ticks + kMaxSettleTicks; ++i) {
    const double s_m = std::min(i * kStepM, length_m);
    const auto p = loaded.path.sample(s_m);
    if (red) {
      Pose(-p.x_m, -p.y_m, p.heading_rad - std::numbers::pi);
    } else {
      Pose(p.x_m, p.y_m, p.heading_rad);
    }
    sim.step(kAutoPeriod);
    if (StepIndex() != start_step || Phase() != autonomous::Phase::DRIVE) {
      advanced = true;
      break;
    }
    if (at) at(s_m);
  }
  ASSERT_TRUE(advanced) << "path '" << name << "' did not finish step "
                        << start_step;
}

void AutonomousTest::Super(superstructure::SuperstructureGoal goal,
                           bool at_goal, bool has_coral, bool has_algae,
                           bool enabled, double max_stable_accel_mps2) {
  PublishSuperstructure(sim, goal, at_goal, has_coral, has_algae, enabled,
                        max_stable_accel_mps2);
}

AutonomousStatus AutonomousTest::Status() {
  auto result = sim.latest<AutonomousStatus>(topics::kStatus);
  EXPECT_TRUE(result.has_value());
  return result.value_or(AutonomousStatus{});
}

autonomous::Phase AutonomousTest::Phase() {
  return sim.latest<AutonomousState>(topics::kState)->phase();
}

std::uint16_t AutonomousTest::StepIndex() {
  return sim.latest<AutonomousState>(topics::kState)->step_index();
}

void AutonomousTest::ExpectReleased() {
  EXPECT_FALSE(Lane<drivetrain::ChassisTarget>("drivetrain").active);
  EXPECT_FALSE(
      Lane<superstructure::SuperstructureTarget>("superstructure").active);
}

drivetrain::ChassisTarget AutonomousTest::Drive() {
  return Lane<drivetrain::ChassisTarget>("drivetrain").message;
}

superstructure::SuperstructureTarget AutonomousTest::SuperCmd() {
  return Lane<superstructure::SuperstructureTarget>("superstructure").message;
}

Life::Life(const std::filesystem::path& output, const char* session)
    : sim_(Make(output / session)), hw_(sim_) {}

talos::testing::Sim Life::Make(const std::filesystem::path& session) {
  std::filesystem::create_directories(session);
  talos::testing::Sim sim{Runfile("TALOS_TEST_CONFIG")};
  sim.set_session_dir(session);
  sim.add<Autonomous>("autonomous");
  return sim;
}

void Life::Mode(unsigned flags, std::uint16_t match_number, bool red) {
  auto packet = talos::testing::DsPacket(flags);
  packet.fms.alliance = red ? ds::Alliance::kRed : ds::Alliance::kBlue;
  packet.fms.match_number = match_number;
  hw_.set_driver_station(packet);
  sim_.step(kDsPeriod);
}

void Life::Step(talos::Duration dt) { sim_.step(dt); }

void Life::Pose(double x, double y, double yaw) {
  PublishPose(sim_, x, y, yaw);
  PublishAttitude(sim_, /*pitch_rad=*/0.0);
}

void Life::Super(superstructure::SuperstructureGoal goal, bool at_goal,
                 bool has_coral) {
  PublishSuperstructure(sim_, goal, at_goal, has_coral, false, true);
}

autonomous::Phase Life::Phase() const {
  return sim_.latest<AutonomousState>(topics::kState)->phase();
}

bool Life::AnyLaneActive() const {
  const auto d = sim_.latest<talos::TargetEnvelope<drivetrain::ChassisTarget>>(
      "/drivetrain/target/auto");
  const auto s =
      sim_.latest<talos::TargetEnvelope<superstructure::SuperstructureTarget>>(
          "/superstructure/target/auto");
  return (d.has_value() && d->active) || (s.has_value() && s->active);
}

talos::TargetEnvelope<superstructure::SuperstructureTarget> Life::SuperLane()
    const {
  return sim_
      .latest<talos::TargetEnvelope<superstructure::SuperstructureTarget>>(
          "/superstructure/target/auto")
      .value_or(talos::TargetEnvelope<superstructure::SuperstructureTarget>{});
}

}  // namespace autonomous
