// REQ-DEV-57, REQ-RT-06, REQ-R2: Tests Reefscape2025Rules through MujocoPlant:
// L1-L4 Coral scoring (Auto/Teleop points, visible in play, branch occupancy,
// unlatch on removal), Reef Algae strip detection, Processor & Barge Net Algae
// scoring, preload_0 placement, Coral Station reserve release, OOB recovery,
// 15 s / 135 s timing, determinism, Reset(), and zero heap allocation.

#include "main_processor/simulation/reefscape_2025/rules.h"

#include <gtest/gtest.h>
#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "sim/sim_generated.h"
#include "talOS/node/allocation_probe.h"
#include "talOS/process/runfile_test_support.h"
#include "talOS/simulation/mujoco/game.h"
#include "talOS/simulation/mujoco/plant.h"
#include "talOS/simulation/mujoco/world_rules.h"

namespace talos::simulation::mujoco {
namespace {

using Mode = MatchInput::Mode;

constexpr uint64_t kSecondUs = 1'000'000;
constexpr int kPreloadCoralIdx = 6;  // First reserve Coral (coral_06).

std::string FieldXml() { return talos::testing::RunfileFromEnv("FIELD_XML"); }

std::string RobotXml(int preloads) {
  std::string sites;
  for (int i = 0; i < preloads; ++i) {
    sites += "<site name=\"preload_" + std::to_string(i) +
             "\" pos=\"0.0 0.0 0.45\"/>";
  }
  return R"(<mujoco><compiler angle="radian"/><worldbody>
  <body name="robot" pos="0 0 0.1">
    <inertial pos="0 0 0" mass="10" diaginertia="1 1 1"/>)" +
         sites + "</body></worldbody></mujoco>";
}

std::unique_ptr<MujocoPlant> MakePlantWithRobot(const std::string& name,
                                                int preloads = 0,
                                                double start_x_m = 2.0,
                                                double start_y_m = 1.5) {
  InstallMujocoProcessHandlers();
  PlantModel model;
  model.field_xml = FieldXml();
  model.robot_xml = ::testing::TempDir() + "/" + name + "_robot.xml";
  std::ofstream(model.robot_xml) << RobotXml(preloads);
  model.start_x_m = start_x_m;
  model.start_y_m = start_y_m;
  model.sleeping = false;
  return MakePlant(model, {});
}

int Id(const mjModel* m, mjtObj type, const std::string& name) {
  const int id = mj_name2id(m, type, name.c_str());
  if (id < 0) throw std::logic_error("no element '" + name + "'");
  return id;
}

std::string CoralName(int k) {
  std::array<char, 16> buf{};
  std::snprintf(buf.data(), buf.size(), "coral_%02d", k);
  return buf.data();
}

std::string AlgaeName(int k) {
  std::array<char, 16> buf{};
  std::snprintf(buf.data(), buf.size(), "algae_%02d", k);
  return buf.data();
}

// Test rule that can teleport pieces into specific sites/positions before a
// step so Reefscape2025Rules::AfterStep evaluates them cleanly.
class PlacerRule final : public WorldRules {
 public:
  struct PendingMove {
    int body_id{-1};
    double x{0.0};
    double y{0.0};
    double z{0.0};
    std::array<double, 4> quat{1.0, 0.0, 0.0, 0.0};
  };

  void Attach(const mjModel_& model, mjData_& /*data*/) override {
    model_ = &model;
  }

  bool BeforeStep(mjModel_& /*model*/, mjData_& data, uint64_t /*step*/,
                  const MatchInput& /*input*/) override {
    for (const PendingMove& m : moves_) {
      if (m.body_id <= 0 || m.body_id >= model_->nbody) continue;
      const int qp = model_->jnt_qposadr[model_->body_jntadr[m.body_id]];
      const int dof = model_->body_dofadr[m.body_id];
      data.qpos[qp + 0] = m.x;
      data.qpos[qp + 1] = m.y;
      data.qpos[qp + 2] = m.z;
      data.qpos[qp + 3] = m.quat[0];
      data.qpos[qp + 4] = m.quat[1];
      data.qpos[qp + 5] = m.quat[2];
      data.qpos[qp + 6] = m.quat[3];
      std::fill_n(data.qvel + dof, 6, 0.0);
    }
    moves_.clear();
    return true;
  }

  bool AfterStep(mjModel_& /*model*/, mjData_& /*data*/, uint64_t /*step*/,
                 const MatchInput& /*input*/) override {
    return true;
  }

  void MoveToSite(const mjModel& model, const mjData& data,
                  const std::string& body_name, const std::string& site_name,
                  double dx_offset_m = 0.0, double dy_offset_m = 0.0,
                  double dz_offset_m = 0.0, bool align_to_site = false) {
    const int b = Id(&model, mjOBJ_BODY, body_name);
    const int s = Id(&model, mjOBJ_SITE, site_name);
    std::array<double, 4> quat{1.0, 0.0, 0.0, 0.0};
    if (align_to_site) {
      mju_mat2Quat(quat.data(), data.site_xmat + 9 * s);
    }
    moves_.push_back({b, data.site_xpos[3 * s + 0] + dx_offset_m,
                      data.site_xpos[3 * s + 1] + dy_offset_m,
                      data.site_xpos[3 * s + 2] + dz_offset_m, quat});
  }

  void MoveToSiteHorizontal(const mjModel& model, const mjData& data,
                            const std::string& body_name,
                            const std::string& site_name,
                            double dz_offset_m = 0.0,
                            double tangent_offset_m = 0.0) {
    const int b = Id(&model, mjOBJ_BODY, body_name);
    const int s = Id(&model, mjOBJ_SITE, site_name);
    const mjtNum* smat = data.site_xmat + 9 * s;
    const std::array<mjtNum, 9> r_horiz = {
        smat[0], -smat[2], smat[1],  smat[3], -smat[5],
        smat[4], smat[6],  -smat[8], smat[7],
    };
    std::array<double, 4> quat{};
    mju_mat2Quat(quat.data(), r_horiz.data());
    moves_.push_back({b, data.site_xpos[3 * s + 0] + smat[1] * tangent_offset_m,
                      data.site_xpos[3 * s + 1] + smat[4] * tangent_offset_m,
                      data.site_xpos[3 * s + 2] + dz_offset_m, quat});
  }

  void MoveToPos(const mjModel& model, const std::string& body_name, double x,
                 double y, double z) {
    moves_.push_back(
        {Id(&model, mjOBJ_BODY, body_name), x, y, z, {1.0, 0.0, 0.0, 0.0}});
  }

  std::string_view failure() const override { return {}; }

 private:
  const mjModel_* model_{nullptr};
  std::vector<PendingMove> moves_;
};

// REQ-DEV-57
TEST(ReefscapeRulesTest, CoralScoringL1ToL4AndUnlatch) {
  auto plant = MakePlantWithRobot("coral_scoring");
  auto placer_owner = std::make_unique<PlacerRule>();
  PlacerRule* placer = placer_owner.get();
  auto rules_owner = MakeReefscape2025Rules(GameOptions{.seed = 1});
  Reefscape2025Rules* rules = rules_owner.get();
  plant->AddRules(*placer_owner);
  plant->AddRules(*rules_owner);

  const mjModel* m = plant->model();
  const mjData* d = plant->data();

  // Auto period: score L1 (3), L2 (4), L3 (6), L4 (7) -> 20 Blue Auto points.
  MatchInput auto_in{Mode::kAutonomous, true, false, true, 1 * kSecondUs};
  plant->SetMatchInput(auto_in);

  placer->MoveToSiteHorizontal(*m, *d, CoralName(0), "blue_reef_l1_f0", 0.02,
                               -0.18);
  placer->MoveToSite(*m, *d, CoralName(1), "blue_reef_l2_f0_a", 0.0, 0.0, 0.0,
                     /*align_to_site=*/true);
  placer->MoveToSite(*m, *d, CoralName(2), "blue_reef_l3_f0_a", 0.0, 0.0, 0.0,
                     /*align_to_site=*/true);
  placer->MoveToSite(*m, *d, CoralName(3), "blue_reef_l4_f0_a", 0.0, 0.0, 0.0,
                     /*align_to_site=*/true);
  plant->Step(1, {});

  auto snap = rules->reefscape_match_snapshot();
  EXPECT_EQ(snap.blue_coral_l1_count, 1u);
  EXPECT_EQ(snap.blue_coral_l2_count, 1u);
  EXPECT_EQ(snap.blue_coral_l3_count, 1u);
  EXPECT_EQ(snap.blue_coral_l4_count, 1u);
  EXPECT_EQ(snap.blue_auto_points, 20u);
  EXPECT_EQ(rules->match_state().blue_points_count(), 20u);

  // Scored Coral remain visible in play (InPlay == true).
  for (int k = 0; k < 4; ++k) {
    EXPECT_TRUE(rules->InPlay(Id(m, mjOBJ_BODY, CoralName(k))));
  }

  // Attempting to score another Coral on already-occupied L4 branch fails to
  // double-score; L1 trough accepts multiple Coral (2 -> +3 auto pts = 23).
  placer->MoveToSite(*m, *d, CoralName(4), "blue_reef_l4_f0_a", 0.0, 0.0, 0.0,
                     /*align_to_site=*/true);
  placer->MoveToSiteHorizontal(*m, *d, CoralName(5), "blue_reef_l1_f0", 0.02,
                               0.18);
  plant->Step(1, {});
  snap = rules->reefscape_match_snapshot();
  EXPECT_EQ(snap.blue_coral_l4_count, 1u);
  EXPECT_EQ(snap.blue_coral_l1_count, 2u);
  EXPECT_EQ(snap.blue_auto_points, 23u);

  // Move both Coral 3 and Coral 4 away from L4 branch -> unlatches (-7 pts).
  placer->MoveToPos(*m, CoralName(3), 2.5, 4.0, 0.2);
  placer->MoveToPos(*m, CoralName(4), 2.5, 3.5, 0.2);
  plant->Step(1, {});
  snap = rules->reefscape_match_snapshot();
  EXPECT_EQ(snap.blue_coral_l4_count, 0u);
  EXPECT_EQ(snap.blue_auto_points, 16u);
  EXPECT_EQ(rules->match_state().blue_points_count(), 16u);

  // Teleop period: re-scoring Coral 3 on Red L4 awards 5 Teleop pts.
  MatchInput teleop_in{Mode::kTeleop, true, false, true, 17 * kSecondUs};
  plant->SetMatchInput(teleop_in);
  placer->MoveToSite(*m, *d, CoralName(3), "red_reef_l4_f0_a", 0.0, 0.0, 0.0,
                     /*align_to_site=*/true);
  plant->Step(1, {});
  snap = rules->reefscape_match_snapshot();
  EXPECT_EQ(snap.red_coral_l4_count, 1u);
  EXPECT_EQ(snap.red_auto_points, 0u);
  EXPECT_EQ(rules->match_state().red_points_count(), 5u);
}

// REQ-DEV-57
TEST(ReefscapeRulesTest, AlgaeProcessorBargeAndStripDetection) {
  auto plant = MakePlantWithRobot("algae_scoring");
  auto placer_owner = std::make_unique<PlacerRule>();
  PlacerRule* placer = placer_owner.get();
  auto rules_owner = MakeReefscape2025Rules(GameOptions{.seed = 2});
  Reefscape2025Rules* rules = rules_owner.get();
  plant->AddRules(*placer_owner);
  plant->AddRules(*rules_owner);

  const mjModel* m = plant->model();
  const mjData* d = plant->data();

  MatchInput teleop_in{Mode::kTeleop, true, false, true, 16 * kSecondUs};
  plant->SetMatchInput(teleop_in);

  // Strip Blue Reef Algae (algae_00) and Red Reef Algae (algae_06), and score
  // Blue Processor (6 pts), Red Processor (6 pts), Blue Barge (4 pts), and Red
  // Barge (4 pts) across the alliance-split Barge Nets.
  placer->MoveToSite(*m, *d, AlgaeName(0), "blue_processor_score");
  placer->MoveToSite(*m, *d, AlgaeName(6), "red_processor_score");
  placer->MoveToSite(*m, *d, AlgaeName(12), "blue_barge_score");
  placer->MoveToSite(*m, *d, AlgaeName(15), "red_barge_score");
  plant->Step(1, {});

  const auto snap = rules->reefscape_match_snapshot();
  EXPECT_EQ(snap.blue_reef_algae_stripped_count, 1u);
  EXPECT_EQ(snap.red_reef_algae_stripped_count, 1u);
  EXPECT_EQ(snap.blue_processor_count, 1u);
  EXPECT_EQ(snap.red_processor_count, 1u);
  EXPECT_EQ(snap.blue_barge_count, 1u);
  EXPECT_EQ(snap.red_barge_count, 1u);
  EXPECT_EQ(rules->match_state().blue_points_count(), 10u);
  EXPECT_EQ(rules->match_state().red_points_count(), 10u);

  // Scored Algae are parked out of play (InPlay == false).
  EXPECT_FALSE(rules->InPlay(Id(m, mjOBJ_BODY, AlgaeName(0))));
  EXPECT_FALSE(rules->InPlay(Id(m, mjOBJ_BODY, AlgaeName(6))));
  EXPECT_FALSE(rules->InPlay(Id(m, mjOBJ_BODY, AlgaeName(12))));
  EXPECT_FALSE(rules->InPlay(Id(m, mjOBJ_BODY, AlgaeName(15))));
}

// REQ-DEV-57, REQ-R2: Hollow Coral sleeved concentrically onto real round L2,
// L3, and L4 pipes and dropped horizontally into L1 trough settles over 3.0 s
// of physics and scores L1+L2+L3+L4 = 20 Blue Auto points.
TEST(ReefscapeRulesTest, HollowCoralPhysicsSleevingScoresL1ToL4) {
  auto plant = MakePlantWithRobot("hollow_coral_physics_scoring");
  auto placer_owner = std::make_unique<PlacerRule>();
  PlacerRule* placer = placer_owner.get();
  auto rules_owner = MakeReefscape2025Rules(GameOptions{.seed = 7});
  Reefscape2025Rules* rules = rules_owner.get();
  plant->AddRules(*placer_owner);
  plant->AddRules(*rules_owner);

  const mjModel* m = plant->model();
  const mjData* d = plant->data();

  MatchInput auto_in{Mode::kAutonomous, true, false, true, 1 * kSecondUs};
  plant->SetMatchInput(auto_in);

  // Free hollow Corals must NOT be misclassified as held by geom 0 (visual).
  EXPECT_EQ(rules->reefscape_match_snapshot().held_coral_count, 0u);

  placer->MoveToSiteHorizontal(*m, *d, CoralName(0), "blue_reef_l1_f0", 0.04);
  placer->MoveToSite(*m, *d, CoralName(1), "blue_reef_l2_f0_a", 0.0, 0.0, 0.0,
                     /*align_to_site=*/true);
  placer->MoveToSite(*m, *d, CoralName(2), "blue_reef_l3_f3_a", 0.0, 0.0, 0.0,
                     /*align_to_site=*/true);
  placer->MoveToSite(*m, *d, CoralName(3), "blue_reef_l4_f0_a", 0.0, 0.0, 0.04,
                     /*align_to_site=*/true);
  constexpr double kPhysicsSettleS = 3.0;
  const int settle_steps =
      static_cast<int>(std::lround(kPhysicsSettleS / m->opt.timestep));
  plant->Step(settle_steps, {});

  const auto snap = rules->reefscape_match_snapshot();
  EXPECT_EQ(snap.blue_coral_l1_count, 1u);
  EXPECT_EQ(snap.blue_coral_l2_count, 1u);
  EXPECT_EQ(snap.blue_coral_l3_count, 1u);
  EXPECT_EQ(snap.blue_coral_l4_count, 1u);
  EXPECT_EQ(snap.blue_auto_points, 20u);
  EXPECT_EQ(rules->match_state().blue_points_count(), 20u);
}

// REQ-DEV-57, REQ-R2: IsPieceHeld inspects colliding wall staves on hollow
// Coral (skipping visual geom 0) so held Corals do not score and free Corals
// do.
TEST(ReefscapeRulesTest, HollowCoralHeldDetectionInspectsCollidingGeoms) {
  class ContactHoldRule final : public WorldRules {
   public:
    explicit ContactHoldRule(int body_id) : body_id_(body_id) {}
    void Attach(const mjModel_& model, mjData_& /*data*/) override {
      model_ = &model;
      const int first = model.body_geomadr[body_id_];
      const int end = first + model.body_geomnum[body_id_];
      for (int g = first; g < end; ++g) {
        if (model.geom_contype[g] != 0) {
          colliding_geom_ = g;
          break;
        }
      }
    }
    bool BeforeStep(mjModel_& model, mjData_& data, uint64_t /*step*/,
                    const MatchInput& /*input*/) override {
      if (colliding_geom_ < 0) return true;
      if (hold_) {
        SetGeomContactOverride(model, data, colliding_geom_, 0, 0);
      } else {
        ClearGeomContactOverride(model, data, colliding_geom_);
      }
      return true;
    }
    bool AfterStep(mjModel_& /*model*/, mjData_& /*data*/, uint64_t /*step*/,
                   const MatchInput& /*input*/) override {
      return true;
    }
    std::string_view failure() const override { return {}; }
    void set_hold(bool hold) { hold_ = hold; }

   private:
    int body_id_{-1};
    int colliding_geom_{-1};
    const mjModel_* model_{nullptr};
    bool hold_{false};
  };

  auto plant = MakePlantWithRobot("hollow_coral_held");
  const int coral0_body = Id(plant->model(), mjOBJ_BODY, CoralName(0));
  auto placer_owner = std::make_unique<PlacerRule>();
  PlacerRule* placer = placer_owner.get();
  auto hold_owner = std::make_unique<ContactHoldRule>(coral0_body);
  ContactHoldRule* hold_rule = hold_owner.get();
  auto rules_owner = MakeReefscape2025Rules(GameOptions{.seed = 8});
  Reefscape2025Rules* rules = rules_owner.get();
  plant->AddRules(*placer_owner);
  plant->AddRules(*hold_owner);
  plant->AddRules(*rules_owner);

  const mjModel* m = plant->model();
  const mjData* d = plant->data();
  plant->SetMatchInput({Mode::kAutonomous, true, false, true, 1 * kSecondUs});

  // While held (colliding stave contype overridden to 0), Coral must not score.
  hold_rule->set_hold(true);
  placer->MoveToSiteHorizontal(*m, *d, CoralName(0), "blue_reef_l1_f0");
  plant->Step(1, {});
  EXPECT_EQ(rules->reefscape_match_snapshot().held_coral_count, 1u);
  EXPECT_EQ(rules->reefscape_match_snapshot().blue_coral_l1_count, 0u);

  // Releasing restores colliding contact and allows scoring immediately.
  hold_rule->set_hold(false);
  placer->MoveToSiteHorizontal(*m, *d, CoralName(0), "blue_reef_l1_f0");
  plant->Step(1, {});
  EXPECT_EQ(rules->reefscape_match_snapshot().held_coral_count, 0u);
  EXPECT_EQ(rules->reefscape_match_snapshot().blue_coral_l1_count, 1u);
}

// REQ-DEV-57
TEST(ReefscapeRulesTest, PreloadStationFeedOobRecoveryAndReset) {
  auto plant =
      MakePlantWithRobot("preload_station_oob", /*preloads=*/1, 1.18, 1.11);
  auto placer_owner = std::make_unique<PlacerRule>();
  PlacerRule* placer = placer_owner.get();
  auto rules_owner = MakeReefscape2025Rules(GameOptions{.seed = 3});
  Reefscape2025Rules* rules = rules_owner.get();
  plant->AddRules(*placer_owner);
  plant->AddRules(*rules_owner);

  const mjModel* m = plant->model();
  const mjData* d = plant->data();

  // Preload coral_06 should be placed at preload_0 and InPlay == true.
  const int preload_body = Id(m, mjOBJ_BODY, CoralName(kPreloadCoralIdx));
  const int preload_site = Id(m, mjOBJ_SITE, "preload_0");
  const int qp_pre = m->jnt_qposadr[m->body_jntadr[preload_body]];
  EXPECT_TRUE(rules->InPlay(preload_body));
  EXPECT_NEAR(d->qpos[qp_pre + 0], d->site_xpos[3 * preload_site + 0], 1e-4);
  EXPECT_NEAR(d->qpos[qp_pre + 1], d->site_xpos[3 * preload_site + 1], 1e-4);

  // Next reserve Coral (coral_07) starts out of play; enabling Teleop while
  // docked near Station 12 triggers Coral Station feed onto the chute.
  const int station_coral = Id(m, mjOBJ_BODY, CoralName(kPreloadCoralIdx + 1));
  EXPECT_FALSE(rules->InPlay(station_coral));
  MatchInput teleop_in{Mode::kTeleop, true, false, true, 16 * kSecondUs};
  plant->SetMatchInput(teleop_in);
  plant->Step(1, {});
  EXPECT_TRUE(rules->InPlay(station_coral));

  // Move Coral 0 out of bounds -> recovered back onto the field.
  placer->MoveToPos(*m, CoralName(0), -3.0, 4.0, 0.2);
  plant->Step(1, {});
  auto snap = rules->reefscape_match_snapshot();
  EXPECT_EQ(snap.oob_returned_count, 1u);
  const int c0_qp =
      m->jnt_qposadr[m->body_jntadr[Id(m, mjOBJ_BODY, CoralName(0))]];
  EXPECT_GT(d->qpos[c0_qp + 0], 0.0);
  EXPECT_LT(d->qpos[c0_qp + 0], 17.548);

  // Reset restores counts, clock, preloads, and reserve state.
  plant->Reset();
  snap = rules->reefscape_match_snapshot();
  EXPECT_EQ(snap.oob_returned_count, 0u);
  EXPECT_EQ(rules->match_state().blue_points_count(), 0u);
  EXPECT_EQ(rules->match_state().red_points_count(), 0u);
  EXPECT_TRUE(rules->InPlay(preload_body));
  EXPECT_FALSE(rules->InPlay(station_coral));
}

// REQ-DEV-57, REQ-R2: Station reserve feed stays idle while disabled or when
// the robot is far from every Coral Station (> 2.5 m), and drops a reserve
// Coral only once enabled with the robot within station-approach range.
TEST(ReefscapeRulesTest, StationFeedRequiresEnabledAndRobotNearStation) {
  constexpr double kFarRobotXM = 8.0;
  constexpr double kFarRobotYM = 4.0;
  constexpr double kRobotZM = 0.0;
  constexpr double kNearStationXM = 1.15;
  constexpr double kNearStationYM = 1.06;

  InstallMujocoProcessHandlers();
  const std::string chassis_xml = ::testing::TempDir() + "/station_chassis.xml";
  std::ofstream(chassis_xml) << R"(<mujoco><compiler angle="radian"/><worldbody>
  <body name="chassis" pos="0 0 0.1">
    <freejoint name="chassis_free"/>
    <inertial pos="0 0 0" mass="10" diaginertia="1 1 1"/>
    <site name="preload_0" pos="0.0 0.0 0.45"/>
  </body></worldbody></mujoco>)";

  PlantModel model;
  model.field_xml = FieldXml();
  model.robot_xml = chassis_xml;
  model.start_x_m = kNearStationXM;
  model.start_y_m = kNearStationYM;
  model.sleeping = false;
  auto plant = MakePlant(model, {});

  auto placer_owner = std::make_unique<PlacerRule>();
  PlacerRule* placer = placer_owner.get();
  auto rules_owner = MakeReefscape2025Rules(GameOptions{.seed = 6});
  Reefscape2025Rules* rules = rules_owner.get();
  plant->AddRules(*placer_owner);
  plant->AddRules(*rules_owner);

  const mjModel* m = plant->model();
  const int station_coral = Id(m, mjOBJ_BODY, CoralName(kPreloadCoralIdx + 1));
  EXPECT_FALSE(rules->InPlay(station_coral));

  // 1. Disabled near station -> must NOT drop Coral onto the floor.
  plant->SetMatchInput({Mode::kTeleop, false, false, true, 16 * kSecondUs});
  plant->Step(20, {});
  EXPECT_FALSE(rules->InPlay(station_coral));

  // 2. Enabled far from all stations (> 2.5 m away) -> must NOT drop Coral.
  placer->MoveToPos(*m, "chassis", kFarRobotXM, kFarRobotYM, kRobotZM);
  plant->SetMatchInput({Mode::kTeleop, true, false, true, 17 * kSecondUs});
  plant->Step(20, {});
  EXPECT_FALSE(rules->InPlay(station_coral));

  // 3. Enabled within 1.05 m of blue_coral_station_0 -> feeds reserve Coral.
  placer->MoveToPos(*m, "chassis", kNearStationXM, kNearStationYM, kRobotZM);
  plant->SetMatchInput({Mode::kTeleop, true, false, true, 18 * kSecondUs});
  plant->Step(1, {});
  EXPECT_TRUE(rules->InPlay(station_coral));
}

// REQ-DEV-57
TEST(ReefscapeRulesTest, MatchTimingIs15sAutoAnd135sTeleop) {
  auto plant = MakePlantWithRobot("timing");
  auto rules_owner = MakeReefscape2025Rules(GameOptions{.seed = 4});
  Reefscape2025Rules* rules = rules_owner.get();
  plant->AddRules(*rules_owner);

  plant->SetMatchInput({Mode::kAutonomous, true, false, true, 0});
  EXPECT_EQ(rules->match_state().period(), ::sim::MatchPeriod::Autonomous);
  EXPECT_EQ(rules->match_state().period_remaining_us(), 15u * kSecondUs);

  plant->SetMatchInput({Mode::kAutonomous, true, false, true, 15 * kSecondUs});
  EXPECT_EQ(rules->match_state().period(), ::sim::MatchPeriod::None);

  plant->SetMatchInput({Mode::kTeleop, true, false, true, 18 * kSecondUs});
  EXPECT_EQ(rules->match_state().period(), ::sim::MatchPeriod::Teleop);
  EXPECT_EQ(rules->match_state().period_remaining_us(), 135u * kSecondUs);

  plant->SetMatchInput(
      {Mode::kTeleop, true, false, true, (18 + 135) * kSecondUs});
  EXPECT_EQ(rules->match_state().period(), ::sim::MatchPeriod::Ended);
}

// REQ-RT-06, REQ-DEV-57
TEST(ReefscapeRulesTest, ZeroHeapAllocationInTickAndReset) {
  if (const auto why = talos::testing::AllocationProbe::Unsupported();
      !why.empty()) {
    GTEST_SKIP() << why;
  }
  auto plant = MakePlantWithRobot("zero_alloc", /*preloads=*/1);
  auto rules_owner = MakeReefscape2025Rules(GameOptions{.seed = 5});
  Reefscape2025Rules* rules = rules_owner.get();
  plant->AddRules(*rules_owner);

  // Warm up one enabled step before probing.
  plant->SetMatchInput({Mode::kTeleop, true, false, true, 20 * kSecondUs});
  plant->Step(1, {});

  talos::testing::AllocationProbe probe;
  probe.start();
  for (int i = 1; i <= 20; ++i) {
    plant->SetMatchInput({Mode::kTeleop, true, false, true,
                          (20 + i) * 2500ULL + 20 * kSecondUs});
    plant->Step(1, {});
    (void)rules->match_state();
    (void)rules->reefscape_match_snapshot();
    (void)rules->Fms();
  }
  plant->Reset();
  EXPECT_EQ(probe.stop(), 0u) << probe.sites();
}

}  // namespace
}  // namespace talos::simulation::mujoco
