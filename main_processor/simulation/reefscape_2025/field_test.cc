// REQ-DEV-38, REQ-R2: Validates the generated 2025 REEFSCAPE MuJoCo field
// model (reefscape_2025.xml): AuditCompiledModel, MuJoCo 3.17.0 physics
// hygiene, 180-deg Blue/Red symmetry, 22 AprilTags vs
// 2025-reefscape-welded.json, Reef L1-L4 branches & Algae cradles, Processors,
// Coral Stations, Barge/Net, and dynamic stability of staged Coral and Algae
// over 5 s.

#include <gtest/gtest.h>
#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <fstream>
#include <memory>
#include <nlohmann/json.hpp>
#include <numbers>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

#include "talOS/process/runfile_test_support.h"
#include "talOS/simulation/mujoco/model_audit.h"

namespace {

constexpr double kFieldLengthM = 17.548;
constexpr double kFieldWidthM = 8.052;
constexpr double kCentreXM = kFieldLengthM / 2.0;
constexpr double kCentreYM = kFieldWidthM / 2.0;
constexpr double kTimestepS = 0.0025;
constexpr double kMaxInitialPenetrationM = 0.002;
constexpr double kPoseTolM = 0.001;
constexpr double kTagSymmetryTolM = 0.002;
constexpr int kTagCount = 22;
constexpr int kCoralCount = 31;
constexpr int kAlgaeCount = 18;
constexpr double kCoralRadiusM = 0.05715;
constexpr double kCoralHalfLenM = 0.151;
constexpr double kCoralMassKg = 0.65;
constexpr double kAlgaeRadiusM = 0.206375;
constexpr double kAlgaeMassKg = 0.60;
constexpr double kSettleDurationS = 5.0;
constexpr double kMaxAlgaeCradleDriftM = 0.025;
constexpr double kMaxMarkDriftM = 0.02;
constexpr double kMaxSettledSpeedMps = 0.03;

struct ModelDeleter {
  void operator()(mjModel* m) const { mj_deleteModel(m); }
};
struct DataDeleter {
  void operator()(mjData* d) const { mj_deleteData(d); }
};
using ModelPtr = std::unique_ptr<mjModel, ModelDeleter>;
using DataPtr = std::unique_ptr<mjData, DataDeleter>;

std::string Runfile(const char* env_var) {
  return talos::testing::RunfileFromEnv(env_var);
}

int Id(const mjModel* m, mjtObj type, const std::string& name) {
  const int id = mj_name2id(m, type, name.c_str());
  if (id < 0) throw std::invalid_argument("missing element: " + name);
  return id;
}

class ReefscapeFieldTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    if (Shared()) return;
    std::array<char, 1024> err{};
    Shared().reset(mj_loadXML(Runfile("FIELD_XML").c_str(), nullptr, err.data(),
                              static_cast<int>(err.size())));
    ASSERT_TRUE(Shared()) << err.data();
  }

  static ModelPtr& Shared() {
    static ModelPtr m;
    return m;
  }

  static const mjModel* model() { return Shared().get(); }
};

// REQ-DEV-38, REQ-R2
TEST_F(ReefscapeFieldTest, CompiledModelPassesStaticAuditAndHygiene) {
  const mjModel* m = model();
  talos::simulation::mujoco::StaticAuditOptions opts;
  opts.max_initial_penetration_m = kMaxInitialPenetrationM;
  const auto report = talos::simulation::mujoco::AuditCompiledModel(*m, opts);
  EXPECT_TRUE(report.ok()) << report.Summary();
  EXPECT_LE(report.max_initial_penetration_m, kMaxInitialPenetrationM);

  EXPECT_DOUBLE_EQ(m->opt.timestep, kTimestepS);
  EXPECT_EQ(m->opt.integrator, mjINT_IMPLICITFAST);
  EXPECT_EQ(m->opt.cone, mjCONE_ELLIPTIC);
  EXPECT_EQ(m->opt.solver, mjSOL_NEWTON);
  EXPECT_EQ(m->opt.iterations, 40);
  EXPECT_EQ(m->opt.noslip_iterations, 0);

  for (int g = 0; g < m->ngeom; ++g) {
    EXPECT_NE(m->geom_type[g], mjGEOM_CAPSULE)
        << "geom #" << g << " uses capsule, breaking GLB parity";
  }

  const int carpet_robot = Id(m, mjOBJ_GEOM, "carpet_robot");
  EXPECT_EQ(m->geom_condim[carpet_robot], 3);
  const int carpet_piece = Id(m, mjOBJ_GEOM, "carpet_piece");
  EXPECT_EQ(m->geom_condim[carpet_piece], 6);
}

// REQ-DEV-38, REQ-R2
TEST_F(ReefscapeFieldTest, ReefBranchesCradlesStationsProcessorsAndBargeExist) {
  const mjModel* m = model();
  const int centre = Id(m, mjOBJ_SITE, "field_centre");
  EXPECT_NEAR(m->site_pos[3 * centre + 0], kCentreXM, kPoseTolM);
  EXPECT_NEAR(m->site_pos[3 * centre + 1], kCentreYM, kPoseTolM);

  for (const std::string side : {"blue", "red"}) {
    Id(m, mjOBJ_SITE, side + "_reef");
    Id(m, mjOBJ_SITE, side + "_processor_score");
    Id(m, mjOBJ_SITE, side + "_barge_score");
    Id(m, mjOBJ_SITE, side + "_coral_station_0");
    Id(m, mjOBJ_SITE, side + "_coral_station_1");
    for (int f = 0; f < 6; ++f) {
      Id(m, mjOBJ_SITE, side + "_reef_l1_f" + std::to_string(f));
      Id(m, mjOBJ_SITE, side + "_algae_reef_" + std::to_string(f));
      for (int lvl = 2; lvl <= 4; ++lvl) {
        for (const char* col : {"a", "b"}) {
          Id(m, mjOBJ_SITE,
             side + "_reef_l" + std::to_string(lvl) + "_f" + std::to_string(f) +
                 "_" + col);
        }
      }
    }
    for (int c = 0; c < 3; ++c) {
      const int cage =
          Id(m, mjOBJ_GEOM, side + "_cage_" + std::to_string(c) + "_frame");
      EXPECT_EQ(m->geom_contype[cage], 0);
      EXPECT_EQ(m->geom_conaffinity[cage], 0);
    }
  }

  // Verify 180-deg Blue/Red symmetry of Reef centres and scoring sites.
  const int b_reef = Id(m, mjOBJ_SITE, "blue_reef");
  const int r_reef = Id(m, mjOBJ_SITE, "red_reef");
  EXPECT_NEAR(m->site_pos[3 * b_reef + 0] + m->site_pos[3 * r_reef + 0],
              kFieldLengthM, kPoseTolM);
  EXPECT_NEAR(m->site_pos[3 * b_reef + 1] + m->site_pos[3 * r_reef + 1],
              kFieldWidthM, kPoseTolM);

  const int b_proc = Id(m, mjOBJ_SITE, "blue_processor_score");
  const int r_proc = Id(m, mjOBJ_SITE, "red_processor_score");
  EXPECT_NEAR(m->site_pos[3 * b_proc + 0] + m->site_pos[3 * r_proc + 0],
              kFieldLengthM, kPoseTolM);
  EXPECT_NEAR(m->site_pos[3 * b_proc + 1] + m->site_pos[3 * r_proc + 1],
              kFieldWidthM, kPoseTolM);
}

// REQ-DEV-38, REQ-R2
TEST_F(ReefscapeFieldTest, AprilTagsMatchJsonAndSymmetry) {
  const mjModel* m = model();
  std::ifstream in(Runfile("TAGS_JSON"));
  ASSERT_TRUE(in.good());
  const nlohmann::json doc = nlohmann::json::parse(in);
  EXPECT_NEAR(doc.at("field-dimensions").at("length").get<double>(),
              kFieldLengthM, kPoseTolM);
  EXPECT_NEAR(doc.at("field-dimensions").at("width").get<double>(),
              kFieldWidthM, kPoseTolM);

  const auto& tags = doc.at("field-tags");
  ASSERT_EQ(tags.size(), static_cast<std::size_t>(kTagCount));
  std::set<int> ids;
  std::array<std::array<double, 3>, kTagCount + 1> tag_pos{};
  for (const auto& t : tags) {
    const int id = t.at("ID").get<int>();
    ASSERT_GE(id, 1);
    ASSERT_LE(id, kTagCount);
    EXPECT_TRUE(ids.insert(id).second);
    const auto& tr = t.at("pose").at("translation");
    const double x = tr.at("x").get<double>();
    const double y = tr.at("y").get<double>();
    const double z = tr.at("z").get<double>();
    tag_pos[static_cast<std::size_t>(id)] = {x, y, z};

    std::array<char, 16> name{};
    std::snprintf(name.data(), name.size(), "tag_%02d", id);
    const int g = Id(m, mjOBJ_GEOM, name.data());
    EXPECT_NEAR(m->geom_pos[3 * g + 0], x, kPoseTolM);
    EXPECT_NEAR(m->geom_pos[3 * g + 1], y, kPoseTolM);
    EXPECT_NEAR(m->geom_pos[3 * g + 2], z, kPoseTolM);
    Id(m, mjOBJ_GEOM, std::string(name.data()) + "_code");
  }
  EXPECT_EQ(ids.size(), static_cast<std::size_t>(kTagCount));

  // Verify Blue/Red symmetry pairs in welded tag layout.
  const std::array<std::pair<int, int>, 11> pairs = {{
      {1, 13},
      {2, 12},
      {3, 16},
      {4, 15},
      {5, 14},
      {6, 19},
      {7, 18},
      {8, 17},
      {9, 22},
      {10, 21},
      {11, 20},
  }};
  for (const auto& [red_id, blue_id] : pairs) {
    const auto& rp = tag_pos[static_cast<std::size_t>(red_id)];
    const auto& bp = tag_pos[static_cast<std::size_t>(blue_id)];
    EXPECT_NEAR(rp[0] + bp[0], kFieldLengthM, kTagSymmetryTolM);
    EXPECT_NEAR(rp[1] + bp[1], kFieldWidthM, kTagSymmetryTolM);
    EXPECT_NEAR(rp[2], bp[2], kTagSymmetryTolM);
  }
}

// REQ-DEV-38, REQ-R2
TEST_F(ReefscapeFieldTest, CoralAndAlgaePropertiesAndStagedStability) {
  const mjModel* m = model();
  for (int i = 0; i < kCoralCount; ++i) {
    std::array<char, 16> name{};
    std::snprintf(name.data(), name.size(), "coral_%02d_geom", i);
    const int g = Id(m, mjOBJ_GEOM, name.data());
    EXPECT_EQ(m->geom_type[g], mjGEOM_CYLINDER);
    EXPECT_NEAR(m->geom_size[3 * g + 0], kCoralRadiusM, 1e-6);
    EXPECT_NEAR(m->geom_size[3 * g + 1], kCoralHalfLenM, 1e-6);
    EXPECT_NEAR(m->body_mass[m->geom_bodyid[g]], kCoralMassKg, 1e-6);
    EXPECT_EQ(m->geom_condim[g], 6);
    EXPECT_EQ(m->geom_contype[g], 2);
    EXPECT_EQ(m->geom_conaffinity[g], 15);
  }
  for (int i = 0; i < kAlgaeCount; ++i) {
    std::array<char, 16> name{};
    std::snprintf(name.data(), name.size(), "algae_%02d_geom", i);
    const int g = Id(m, mjOBJ_GEOM, name.data());
    EXPECT_EQ(m->geom_type[g], mjGEOM_SPHERE);
    EXPECT_NEAR(m->geom_size[3 * g + 0], kAlgaeRadiusM, 1e-6);
    EXPECT_NEAR(m->body_mass[m->geom_bodyid[g]], kAlgaeMassKg, 1e-6);
    EXPECT_EQ(m->geom_condim[g], 6);
    EXPECT_EQ(m->geom_contype[g], 2);
    EXPECT_EQ(m->geom_conaffinity[g], 15);
  }

  // Step 5.0 s and confirm staged Reef Algae stay in their cradles and mark
  // pieces stay at rest on the carpet with zero MuJoCo warnings.
  DataPtr d(mj_makeData(m));
  ASSERT_TRUE(d);
  mj_forward(m, d.get());

  std::vector<std::array<double, 3>> init_algae(kAlgaeCount);
  for (int i = 0; i < kAlgaeCount; ++i) {
    std::array<char, 16> name{};
    std::snprintf(name.data(), name.size(), "algae_%02d", i);
    const int b = Id(m, mjOBJ_BODY, name.data());
    const int qp = m->jnt_qposadr[m->body_jntadr[b]];
    init_algae[static_cast<std::size_t>(i)] = {d->qpos[qp], d->qpos[qp + 1],
                                               d->qpos[qp + 2]};
  }
  std::vector<std::array<double, 3>> init_mark_coral(6);
  for (int i = 0; i < 6; ++i) {
    std::array<char, 16> name{};
    std::snprintf(name.data(), name.size(), "coral_%02d", i);
    const int b = Id(m, mjOBJ_BODY, name.data());
    const int qp = m->jnt_qposadr[m->body_jntadr[b]];
    init_mark_coral[static_cast<std::size_t>(i)] = {
        d->qpos[qp], d->qpos[qp + 1], d->qpos[qp + 2]};
  }

  const int steps =
      static_cast<int>(std::lround(kSettleDurationS / m->opt.timestep));
  for (int s = 0; s < steps; ++s) {
    mj_step(m, d.get());
  }
  for (int w = 0; w < mjNWARNING; ++w) {
    EXPECT_EQ(d->warning[w].number, 0) << "MuJoCo warning #" << w;
  }

  for (int i = 0; i < kAlgaeCount; ++i) {
    std::array<char, 16> name{};
    std::snprintf(name.data(), name.size(), "algae_%02d", i);
    const int b = Id(m, mjOBJ_BODY, name.data());
    const int qp = m->jnt_qposadr[m->body_jntadr[b]];
    const int dof = m->body_dofadr[b];
    const auto& p0 = init_algae[static_cast<std::size_t>(i)];
    const double drift = std::hypot(
        d->qpos[qp] - p0[0], d->qpos[qp + 1] - p0[1], d->qpos[qp + 2] - p0[2]);
    const double speed =
        std::hypot(d->qvel[dof], d->qvel[dof + 1], d->qvel[dof + 2]);
    const double tol = (i < 12) ? kMaxAlgaeCradleDriftM : kMaxMarkDriftM;
    EXPECT_LT(drift, tol) << name.data() << " drifted off cradle/mark";
    EXPECT_LT(speed, kMaxSettledSpeedMps) << name.data() << " did not settle";
  }

  for (int i = 0; i < 6; ++i) {
    std::array<char, 16> name{};
    std::snprintf(name.data(), name.size(), "coral_%02d", i);
    const int b = Id(m, mjOBJ_BODY, name.data());
    const int qp = m->jnt_qposadr[m->body_jntadr[b]];
    const int dof = m->body_dofadr[b];
    const auto& p0 = init_mark_coral[static_cast<std::size_t>(i)];
    const double drift = std::hypot(
        d->qpos[qp] - p0[0], d->qpos[qp + 1] - p0[1], d->qpos[qp + 2] - p0[2]);
    const double speed =
        std::hypot(d->qvel[dof], d->qvel[dof + 1], d->qvel[dof + 2]);
    EXPECT_LT(drift, kMaxMarkDriftM) << name.data() << " toppled or drifted";
    EXPECT_LT(speed, kMaxSettledSpeedMps) << name.data() << " did not settle";
  }
}

// REQ-DEV-38, REQ-R2: Solid Coral cylinders dropped or ejected at realistic
// robot release speeds (1.8-2.2 m/s) settle stably inside L2, L3, and L4
// branch catch saddles without bouncing off or penetrating.
TEST_F(ReefscapeFieldTest, CoralEjectedOntoL2L3L4BranchesSettlesInCradles) {
  const mjModel* m = model();
  const int coral_body = Id(m, mjOBJ_BODY, "coral_06");
  const int coral_qp = m->jnt_qposadr[m->body_jntadr[coral_body]];
  const int coral_dof = m->body_dofadr[coral_body];

  constexpr double kDropOffsetXM = 0.02;
  constexpr double kDropOffsetZM = 0.14;
  constexpr double kEjectOffsetXM = 0.24;
  constexpr double kEjectOffsetZM = 0.14;
  constexpr double kEjectLowMps = 1.8;
  constexpr double kEjectHighMps = 2.2;
  constexpr double kEjectDownRatio = 0.30;
  constexpr double kBranchSettleS = 2.0;
  constexpr double kMaxBranchSpeedMps = 0.10;
  // Horizontal cylinder aligned with Reef branch face X-axis (90 deg about Y).
  struct Trial {
    const char* site;
    double offset_outward_m;
    double offset_z_m;
    double speed_mps;
  };
  // Use Face 3 (L3 Algae staged, L2 unobstructed) for L2/L4 and Face 0 (L2
  // Algae staged, L3 unobstructed) for L3.
  const std::array<Trial, 6> trials = {{
      {"blue_reef_l2_f3_a", kDropOffsetXM, kDropOffsetZM, 0.0},
      {"blue_reef_l2_f3_a", kEjectOffsetXM, kEjectOffsetZM, kEjectLowMps},
      {"blue_reef_l3_f0_a", kDropOffsetXM, kDropOffsetZM, 0.0},
      {"blue_reef_l3_f0_a", kEjectOffsetXM, kEjectOffsetZM, kEjectLowMps},
      {"blue_reef_l4_f3_a", kDropOffsetXM, kDropOffsetZM, 0.0},
      {"blue_reef_l4_f3_a", kEjectOffsetXM, kEjectOffsetZM, kEjectHighMps},
  }};

  const int steps =
      static_cast<int>(std::lround(kBranchSettleS / m->opt.timestep));
  for (const Trial& t : trials) {
    DataPtr d(mj_makeData(m));
    ASSERT_TRUE(d);
    mj_forward(m, d.get());

    const int site = Id(m, mjOBJ_SITE, t.site);
    const mjtNum* spos = d->site_xpos + 3 * site;
    const mjtNum* smat = d->site_xmat + 9 * site;
    const mjtNum* ssize = m->site_size + 3 * site;
    // Outward radial direction in XY is site local +X (column 0 of smat).
    const double nx = smat[0];
    const double ny = smat[3];

    d->qpos[coral_qp + 0] = spos[0] + nx * t.offset_outward_m;
    d->qpos[coral_qp + 1] = spos[1] + ny * t.offset_outward_m;
    d->qpos[coral_qp + 2] = spos[2] + t.offset_z_m;
    // Orient Coral cylinder axis (+Z_body) along site local +X (nx, ny, 0).
    const std::array<mjtNum, 9> rmat = {
        0.0, -ny, nx, 0.0, nx, ny, -1.0, 0.0, 0.0,
    };
    mju_mat2Quat(d->qpos + coral_qp + 3, rmat.data());
    std::fill_n(d->qvel + coral_dof, 6, 0.0);
    if (t.speed_mps > 0.0) {
      d->qvel[coral_dof + 0] = -nx * t.speed_mps;
      d->qvel[coral_dof + 1] = -ny * t.speed_mps;
      d->qvel[coral_dof + 2] = -t.speed_mps * kEjectDownRatio;
    }
    mj_forward(m, d.get());

    for (int s = 0; s < steps; ++s) {
      mj_step(m, d.get());
    }
    for (int w = 0; w < mjNWARNING; ++w) {
      EXPECT_EQ(d->warning[w].number, 0)
          << "MuJoCo warning #" << w << " on " << t.site;
    }

    const double dx = d->qpos[coral_qp + 0] - spos[0];
    const double dy = d->qpos[coral_qp + 1] - spos[1];
    const double dz = d->qpos[coral_qp + 2] - spos[2];
    const double lx = smat[0] * dx + smat[3] * dy + smat[6] * dz;
    const double ly = smat[1] * dx + smat[4] * dy + smat[7] * dz;
    const double lz = smat[2] * dx + smat[5] * dy + smat[8] * dz;
    const double speed = std::hypot(d->qvel[coral_dof], d->qvel[coral_dof + 1],
                                    d->qvel[coral_dof + 2]);
    EXPECT_LE(std::fabs(lx), ssize[0])
        << t.site << " speed=" << t.speed_mps << " lx=" << lx;
    EXPECT_LE(std::fabs(ly), ssize[1])
        << t.site << " speed=" << t.speed_mps << " ly=" << ly;
    EXPECT_LE(std::fabs(lz), ssize[2])
        << t.site << " speed=" << t.speed_mps << " lz=" << lz;
    EXPECT_LT(speed, kMaxBranchSpeedMps)
        << t.site << " speed=" << t.speed_mps << " did not settle";
  }
}

// REQ-DEV-38, REQ-R2: Reserve Coral released at blue_coral_station_0 slides
// down the 55-deg chute into the field rather than backward behind the wall.
TEST_F(ReefscapeFieldTest, CoralSlidesDownStationChuteIntoField) {
  const mjModel* m = model();
  DataPtr d(mj_makeData(m));
  ASSERT_TRUE(d);
  mj_forward(m, d.get());

  const int site = Id(m, mjOBJ_SITE, "blue_coral_station_0");
  const int coral = Id(m, mjOBJ_BODY, "coral_07");
  const int qp = m->jnt_qposadr[m->body_jntadr[coral]];
  const int dof = m->body_dofadr[coral];

  const mjtNum* spos = d->site_xpos + 3 * site;
  const mjtNum* squ = m->site_quat + 4 * site;
  d->qpos[qp + 0] = spos[0];
  d->qpos[qp + 1] = spos[1];
  d->qpos[qp + 2] = spos[2];
  d->qpos[qp + 3] = squ[0];
  d->qpos[qp + 4] = squ[1];
  d->qpos[qp + 5] = squ[2];
  d->qpos[qp + 6] = squ[3];
  std::fill_n(d->qvel + dof, 6, 0.0);
  mj_forward(m, d.get());

  constexpr double kSlideDurationS = 0.80;
  constexpr double kMinFieldXM = 0.90;
  constexpr double kMinFieldYM = 0.70;
  const int steps =
      static_cast<int>(std::lround(kSlideDurationS / m->opt.timestep));
  for (int s_idx = 0; s_idx < steps; ++s_idx) {
    mj_step(m, d.get());
  }
  for (int w = 0; w < mjNWARNING; ++w) {
    EXPECT_EQ(d->warning[w].number, 0) << "MuJoCo warning #" << w;
  }
  EXPECT_GT(d->qpos[qp + 0], kMinFieldXM)
      << "station Coral fell behind wall instead of into field";
  EXPECT_GT(d->qpos[qp + 1], kMinFieldYM)
      << "station Coral fell behind wall instead of into field";
}

}  // namespace
