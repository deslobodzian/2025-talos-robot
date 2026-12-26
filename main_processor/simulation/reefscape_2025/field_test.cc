// REQ-DEV-38, REQ-R2: Validates the generated 2025 REEFSCAPE MuJoCo field
// model (reefscape_2025.xml): AuditCompiledModel, MuJoCo 3.17.0 physics
// hygiene, 180-deg Blue/Red symmetry, 22 AprilTags vs
// 2025-reefscape-welded.json, official FE-2025 open purple-pipe Reef (zero
// fake saddles/cradles), alliance-split Barge Nets & 6 Cages, Processor, Coral
// Stations, hollow 12-stave Coral sleeving over L2/L3/L4 pipes and L1 trough,
// and dynamic stability of Mark Algae on hollow Coral and Reef Algae on pipes.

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

constexpr double kFieldLengthM = 17.548225;
constexpr double kFieldWidthM = 8.0518;
constexpr double kTimestepS = 0.0025;
constexpr double kMaxInitialPenetrationM = 0.002;
constexpr double kPoseTolM = 0.001;
constexpr double kTagSymmetryTolM = 0.002;
constexpr int kTagCount = 22;
constexpr int kCoralCount = 31;
constexpr int kAlgaeCount = 18;
constexpr int kCoralStaveCount = 12;
// The visual cylinder, the staves, and the smooth cylinder grips push on.
constexpr int kCoralGeomCount = 1 + kCoralStaveCount + 1;
constexpr int kCoralGripContype = 32;
constexpr double kCoralOuterRadiusM = 0.05715;
constexpr double kCoralHalfLenM = 0.1508125;
constexpr double kCoralMassKg = 0.65;
constexpr double kAlgaeRadiusM = 0.2032;
constexpr double kAlgaeMassKg = 0.60;
constexpr double kExpectedMarkAlgaeZM = 0.49838;
constexpr double kExpectedReefAlgaeL2ZM = 0.9094;
constexpr double kExpectedReefAlgaeL3ZM = 1.3133;
constexpr double kExpectedReefCoreMaxZM = 0.518;
constexpr double kExpectedPipeRadiusM = 0.0211;
constexpr double kExpectedPipeSiteRadiusM = 0.095;
constexpr double kExpectedPipeSiteHalfLenM = 0.160;
constexpr double kExpectedProcessorSillM = 0.0508;
constexpr double kExpectedProcessorTopM = 0.6858;
constexpr double kSettleDurationS = 5.0;
constexpr double kMaxReefAlgaeDriftM = 0.015;
constexpr double kMaxMarkDriftM = 0.015;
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
TEST_F(ReefscapeFieldTest, OfficialFe2025ReefBargeProcessorAndStations) {
  const mjModel* m = model();
  const int centre = Id(m, mjOBJ_SITE, "field_centre");
  EXPECT_NEAR(m->site_pos[3 * centre + 0], 0.0, kPoseTolM);
  EXPECT_NEAR(m->site_pos[3 * centre + 1], 0.0, kPoseTolM);

  // Reef inner hex platform stops at z = 0.518 m in world frame (open pipework
  // above). Transform compiled mesh vertices through blue_reef_core's world
  // pose because MuJoCo centers/rotates mesh vertices into principal axes.
  DataPtr d(mj_makeData(m));
  ASSERT_TRUE(d);
  mj_forward(m, d.get());
  const int core_geom = Id(m, mjOBJ_GEOM, "blue_reef_core");
  const int core_mesh = m->geom_dataid[core_geom];
  ASSERT_GE(core_mesh, 0);
  const int vert_adr = m->mesh_vertadr[core_mesh];
  const int vert_num = m->mesh_vertnum[core_mesh];
  const mjtNum* gpos = d->geom_xpos + 3 * core_geom;
  const mjtNum* gmat = d->geom_xmat + 9 * core_geom;
  double core_max_z = -1e9;
  for (int v = 0; v < vert_num; ++v) {
    const float* lv = m->mesh_vert + 3 * (vert_adr + v);
    const double wz =
        gpos[2] + gmat[6] * lv[0] + gmat[7] * lv[1] + gmat[8] * lv[2];
    core_max_z = std::max(core_max_z, wz);
  }
  EXPECT_NEAR(core_max_z, kExpectedReefCoreMaxZM, kPoseTolM);

  // Confirm ZERO fake branch catch saddles or gray Algae cradle trays exist.
  EXPECT_EQ(mj_name2id(m, mjOBJ_GEOM, "blue_reef_l2_floor_f0_a"), -1);
  EXPECT_EQ(mj_name2id(m, mjOBJ_GEOM, "blue_reef_l4_floor_f0_a"), -1);
  EXPECT_EQ(mj_name2id(m, mjOBJ_GEOM, "blue_reef_algae_cradle_rear_f0"), -1);
  EXPECT_EQ(mj_name2id(m, mjOBJ_GEOM, "blue_reef_algae_guide_l_f0"), -1);

  for (const std::string side : {"blue", "red"}) {
    Id(m, mjOBJ_SITE, side + "_reef");
    Id(m, mjOBJ_SITE, side + "_processor_score");
    Id(m, mjOBJ_SITE, side + "_barge_score");
    Id(m, mjOBJ_SITE, side + "_coral_station_0");
    Id(m, mjOBJ_SITE, side + "_coral_station_1");
    for (int f = 0; f < 6; ++f) {
      const int l1_site =
          Id(m, mjOBJ_SITE, side + "_reef_l1_f" + std::to_string(f));
      EXPECT_EQ(m->site_type[l1_site], mjGEOM_BOX);
      const int algae_site =
          Id(m, mjOBJ_SITE, side + "_algae_reef_" + std::to_string(f));
      // Official FE-2025 alternation: Face 0,2,4 = L3; Face 1,3,5 = L2.
      const double expected_algae_z =
          (f % 2 == 0) ? kExpectedReefAlgaeL3ZM : kExpectedReefAlgaeL2ZM;
      EXPECT_NEAR(m->site_pos[3 * algae_site + 2], expected_algae_z, kPoseTolM);

      for (const char* col : {"a", "b"}) {
        const std::string suffix = "_f" + std::to_string(f) + "_" + col;
        const int trunk = Id(m, mjOBJ_GEOM, side + "_reef_trunk" + suffix);
        EXPECT_EQ(m->geom_type[trunk], mjGEOM_CYLINDER);
        EXPECT_NEAR(m->geom_size[3 * trunk + 0], kExpectedPipeRadiusM, 1e-5);
        for (int lvl = 2; lvl <= 4; ++lvl) {
          const int site = Id(m, mjOBJ_SITE,
                              side + "_reef_l" + std::to_string(lvl) + suffix);
          EXPECT_EQ(m->site_type[site], mjGEOM_CYLINDER);
          EXPECT_NEAR(m->site_size[3 * site + 0], kExpectedPipeSiteRadiusM,
                      1e-5);
          EXPECT_NEAR(m->site_size[3 * site + 1], kExpectedPipeSiteHalfLenM,
                      1e-5);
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

  // Barge Nets are alliance-split along Y: in the field frame (origin at the
  // centre, +X toward the Blue wall, +Y toward the Blue Processor) Blue's is at
  // y < 0.
  const int b_barge = Id(m, mjOBJ_SITE, "blue_barge_score");
  const int r_barge = Id(m, mjOBJ_SITE, "red_barge_score");
  const double b_y_min =
      m->site_pos[3 * b_barge + 1] - m->site_size[3 * b_barge + 1];
  const double b_y_max =
      m->site_pos[3 * b_barge + 1] + m->site_size[3 * b_barge + 1];
  const double r_y_min =
      m->site_pos[3 * r_barge + 1] - m->site_size[3 * r_barge + 1];
  const double r_y_max =
      m->site_pos[3 * r_barge + 1] + m->site_size[3 * r_barge + 1];
  EXPECT_LT(b_y_max, -0.15);
  EXPECT_GT(b_y_min, -kFieldWidthM / 2.0 + 0.15);
  EXPECT_GT(r_y_min, 0.15);
  EXPECT_LT(r_y_max, kFieldWidthM / 2.0 - 0.15);

  // Official Processor 2 in sill (0.0508 m) and 25 in opening up to 0.6858 m.
  const int proc_sill = Id(m, mjOBJ_GEOM, "blue_processor_sill");
  const double sill_top =
      m->geom_pos[3 * proc_sill + 2] + m->geom_size[3 * proc_sill + 2];
  EXPECT_NEAR(sill_top, kExpectedProcessorSillM, kPoseTolM);
  const int proc_hdr = Id(m, mjOBJ_GEOM, "blue_processor_header");
  const double hdr_bot =
      m->geom_pos[3 * proc_hdr + 2] - m->geom_size[3 * proc_hdr + 2];
  EXPECT_NEAR(hdr_bot, kExpectedProcessorTopM, kPoseTolM);

  // 180-deg Blue/Red symmetry of Reef centres, Processors, and Barge sites.
  const int b_reef = Id(m, mjOBJ_SITE, "blue_reef");
  const int r_reef = Id(m, mjOBJ_SITE, "red_reef");
  EXPECT_NEAR(m->site_pos[3 * b_reef + 0] + m->site_pos[3 * r_reef + 0], 0.0,
              kPoseTolM);
  EXPECT_NEAR(m->site_pos[3 * b_reef + 1] + m->site_pos[3 * r_reef + 1], 0.0,
              kPoseTolM);

  const int b_proc = Id(m, mjOBJ_SITE, "blue_processor_score");
  const int r_proc = Id(m, mjOBJ_SITE, "red_processor_score");
  EXPECT_NEAR(m->site_pos[3 * b_proc + 0] + m->site_pos[3 * r_proc + 0], 0.0,
              kPoseTolM);
  EXPECT_NEAR(m->site_pos[3 * b_proc + 1] + m->site_pos[3 * r_proc + 1], 0.0,
              kPoseTolM);
  EXPECT_NEAR(m->site_pos[3 * b_barge + 0] + m->site_pos[3 * r_barge + 0], 0.0,
              kPoseTolM);
  EXPECT_NEAR(m->site_pos[3 * b_barge + 1] + m->site_pos[3 * r_barge + 1], 0.0,
              kPoseTolM);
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
    // The JSON's origin is the Blue corner; the field frame is at the centre,
    // turned 180 degrees (REQ-CONTRACT-03).
    const double x = kFieldLengthM / 2.0 - tr.at("x").get<double>();
    const double y = kFieldWidthM / 2.0 - tr.at("y").get<double>();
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
    EXPECT_NEAR(rp[0] + bp[0], 0.0, kTagSymmetryTolM);
    EXPECT_NEAR(rp[1] + bp[1], 0.0, kTagSymmetryTolM);
    EXPECT_NEAR(rp[2], bp[2], kTagSymmetryTolM);
  }
}

// REQ-DEV-38, REQ-R2: True hollow 12-stave Coral, Mark Algae resting directly
// atop upright hollow Mark Coral, and all 12 Reef Algae resting directly on
// the purple pipes (zero cradle trays) with < 15 mm drift over 5.0 s.
TEST_F(ReefscapeFieldTest, HollowCoralAndAlgaeStagedStability) {
  const mjModel* m = model();
  for (int i = 0; i < kCoralCount; ++i) {
    std::array<char, 32> body_name{};
    std::snprintf(body_name.data(), body_name.size(), "coral_%02d", i);
    const int b = Id(m, mjOBJ_BODY, body_name.data());
    EXPECT_EQ(m->body_geomnum[b], kCoralGeomCount);
    EXPECT_NEAR(m->body_mass[b], kCoralMassKg, 1e-6);

    const int vis = m->body_geomadr[b];
    EXPECT_EQ(m->geom_type[vis], mjGEOM_CYLINDER);
    EXPECT_NEAR(m->geom_size[3 * vis + 0], kCoralOuterRadiusM, 1e-6);
    EXPECT_NEAR(m->geom_size[3 * vis + 1], kCoralHalfLenM, 1e-6);
    EXPECT_EQ(m->geom_contype[vis], 0);
    EXPECT_EQ(m->geom_conaffinity[vis], 0);
    EXPECT_EQ(m->geom_group[vis], 2);

    for (int k = 0; k < kCoralStaveCount; ++k) {
      const int w = vis + 1 + k;
      EXPECT_EQ(m->geom_type[w], mjGEOM_BOX);
      EXPECT_EQ(m->geom_contype[w], 2);
      EXPECT_EQ(m->geom_conaffinity[w], 15);
      EXPECT_EQ(m->geom_condim[w], 3);
      EXPECT_EQ(m->geom_group[w], 3);
    }
    const int grip = vis + 1 + kCoralStaveCount;
    EXPECT_EQ(m->geom_type[grip], mjGEOM_CYLINDER);
    EXPECT_EQ(m->geom_contype[grip], kCoralGripContype);
    EXPECT_EQ(m->geom_conaffinity[grip], 0);
  }
  for (int i = 0; i < kAlgaeCount; ++i) {
    std::array<char, 24> name{};
    std::snprintf(name.data(), name.size(), "algae_%02d_geom", i);
    const int g = Id(m, mjOBJ_GEOM, name.data());
    EXPECT_EQ(m->geom_type[g], mjGEOM_SPHERE);
    EXPECT_NEAR(m->geom_size[3 * g + 0], kAlgaeRadiusM, 1e-6);
    EXPECT_NEAR(m->body_mass[m->geom_bodyid[g]], kAlgaeMassKg, 1e-6);
    EXPECT_EQ(m->geom_condim[g], 6);
    EXPECT_EQ(m->geom_contype[g], 2);
    EXPECT_EQ(m->geom_conaffinity[g], 15);
  }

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
    // Verify Mark Algae rests directly above Mark Coral at the same (x, y).
    const auto& ma = init_algae[static_cast<std::size_t>(12 + i)];
    EXPECT_NEAR(ma[0], init_mark_coral[static_cast<std::size_t>(i)][0], 1e-4);
    EXPECT_NEAR(ma[1], init_mark_coral[static_cast<std::size_t>(i)][1], 1e-4);
    EXPECT_NEAR(ma[2], kExpectedMarkAlgaeZM, kPoseTolM);
  }

  const int steps =
      static_cast<int>(std::lround(kSettleDurationS / m->opt.timestep));
  for (int s = 0; s < steps; ++s) {
    mj_step(m, d.get());
  }
  for (int w = 0; w < mjNWARNING; ++w) {
    EXPECT_EQ(d->warning[w].number, 0) << "MuJoCo warning #" << w;
  }

  double max_reef_algae_drift_m = 0.0;
  double max_mark_algae_drift_m = 0.0;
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
    if (i < 12) {
      max_reef_algae_drift_m = std::max(max_reef_algae_drift_m, drift);
      EXPECT_LT(drift, kMaxReefAlgaeDriftM)
          << name.data() << " drifted off purple pipes (" << drift << " m)";
    } else {
      max_mark_algae_drift_m = std::max(max_mark_algae_drift_m, drift);
      EXPECT_LT(drift, kMaxMarkDriftM)
          << name.data() << " drifted off hollow Mark Coral (" << drift
          << " m)";
    }
    EXPECT_LT(speed, kMaxSettledSpeedMps) << name.data() << " did not settle";
  }

  double max_mark_coral_drift_m = 0.0;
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
    max_mark_coral_drift_m = std::max(max_mark_coral_drift_m, drift);
    EXPECT_LT(drift, kMaxMarkDriftM)
        << name.data() << " toppled under Mark Algae (" << drift << " m)";
    EXPECT_LT(speed, kMaxSettledSpeedMps) << name.data() << " did not settle";
  }
  RecordProperty("max_reef_algae_drift_mm",
                 std::to_string(max_reef_algae_drift_m * 1000.0));
  RecordProperty("max_mark_algae_drift_mm",
                 std::to_string(max_mark_algae_drift_m * 1000.0));
  RecordProperty("max_mark_coral_drift_mm",
                 std::to_string(max_mark_coral_drift_m * 1000.0));
}

// REQ-DEV-38, REQ-R2: Hollow Coral sleeves concentrically onto real round L2
// (35 deg), L3 (35 deg), and L4 (vertical) purple pipes and hangs stably for
// 3.0 s without falling off or clipping; horizontal Coral dropped into L1
// trough settles cleanly inside the sloped trough.
TEST_F(ReefscapeFieldTest, HollowCoralSleevesOntoL2L3L4PipesAndL1Trough) {
  const mjModel* m = model();
  const int coral_body = Id(m, mjOBJ_BODY, "coral_06");
  const int coral_qp = m->jnt_qposadr[m->body_jntadr[coral_body]];
  const int coral_dof = m->body_dofadr[coral_body];

  constexpr double kSleeveSettleS = 3.0;
  constexpr double kMaxPipeSpeedMps = 0.05;
  constexpr double kMinAxisCos = 0.85;  // stays within ~32 deg of pipe axis
  const int steps =
      static_cast<int>(std::lround(kSleeveSettleS / m->opt.timestep));

  // Face 0 has L3 Algae -> L2 and L4 unobstructed; Face 3 has L2 Algae -> L3
  // and L4 unobstructed. Test both direct concentric placement and realistic
  // coaxial ejection from outside each pipe tip (matching Spectre scoring).
  struct PipeTrial {
    const char* site;
    double axial_offset_m;
    double axial_speed_mps;
  };
  const std::array<PipeTrial, 5> pipe_trials = {{
      {"blue_reef_l2_f0_a", 0.04, -0.35},
      {"blue_reef_l2_f0_b", 0.26, -1.20},
      {"blue_reef_l3_f3_a", 0.26, -1.20},
      {"blue_reef_l4_f0_a", 0.04, 0.0},
      {"blue_reef_l4_f3_b", 0.24, -0.50},
  }};

  for (const PipeTrial& t : pipe_trials) {
    DataPtr d(mj_makeData(m));
    ASSERT_TRUE(d);
    mj_forward(m, d.get());

    const int site = Id(m, mjOBJ_SITE, t.site);
    const mjtNum* spos = d->site_xpos + 3 * site;
    const mjtNum* smat = d->site_xmat + 9 * site;
    const mjtNum* ssize = m->site_size + 3 * site;
    ASSERT_EQ(m->site_type[site], mjGEOM_CYLINDER);
    // Pipe axis is cylinder site local +Z (column 2 of site_xmat).
    const double ax = smat[2];
    const double ay = smat[5];
    const double az = smat[8];

    d->qpos[coral_qp + 0] = spos[0] + ax * t.axial_offset_m;
    d->qpos[coral_qp + 1] = spos[1] + ay * t.axial_offset_m;
    d->qpos[coral_qp + 2] = spos[2] + az * t.axial_offset_m;
    mju_mat2Quat(d->qpos + coral_qp + 3, smat);
    std::fill_n(d->qvel + coral_dof, 6, 0.0);
    d->qvel[coral_dof + 0] = ax * t.axial_speed_mps;
    d->qvel[coral_dof + 1] = ay * t.axial_speed_mps;
    d->qvel[coral_dof + 2] = az * t.axial_speed_mps;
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
    const double r_perp = std::hypot(lx, ly);
    const double speed = std::hypot(d->qvel[coral_dof], d->qvel[coral_dof + 1],
                                    d->qvel[coral_dof + 2]);

    // Verify Coral axis stays sleeved around the pipe (aligned with site +Z).
    const mjtNum* cmat = d->xmat + 9 * coral_body;
    const double axis_cos =
        std::fabs(cmat[2] * ax + cmat[5] * ay + cmat[8] * az);
    EXPECT_LE(r_perp, ssize[0])
        << t.site << " slipped off pipe, r_perp=" << r_perp;
    EXPECT_LE(std::fabs(lz), ssize[1])
        << t.site << " slid past pipe, lz=" << lz;
    EXPECT_GT(axis_cos, kMinAxisCos)
        << t.site << " tilted off pipe, cos=" << axis_cos;
    EXPECT_LT(speed, kMaxPipeSpeedMps) << t.site << " did not settle";
  }

  // Drop horizontal hollow Coral into L1 trough and verify it settles inside.
  DataPtr d(mj_makeData(m));
  ASSERT_TRUE(d);
  mj_forward(m, d.get());
  const int l1_site = Id(m, mjOBJ_SITE, "blue_reef_l1_f0");
  const mjtNum* spos = d->site_xpos + 3 * l1_site;
  const mjtNum* smat = d->site_xmat + 9 * l1_site;
  const mjtNum* ssize = m->site_size + 3 * l1_site;
  d->qpos[coral_qp + 0] = spos[0];
  d->qpos[coral_qp + 1] = spos[1];
  d->qpos[coral_qp + 2] = spos[2] + 0.04;
  // Align Coral local +Z horizontally along trough tangent (site local +Y).
  const std::array<mjtNum, 9> r_horiz = {
      smat[0], -smat[2], smat[1],  smat[3], -smat[5],
      smat[4], smat[6],  -smat[8], smat[7],
  };
  mju_mat2Quat(d->qpos + coral_qp + 3, r_horiz.data());
  std::fill_n(d->qvel + coral_dof, 6, 0.0);
  mj_forward(m, d.get());
  for (int s = 0; s < steps; ++s) {
    mj_step(m, d.get());
  }
  const double dx = d->qpos[coral_qp + 0] - spos[0];
  const double dy = d->qpos[coral_qp + 1] - spos[1];
  const double dz = d->qpos[coral_qp + 2] - spos[2];
  const double lx = smat[0] * dx + smat[3] * dy + smat[6] * dz;
  const double ly = smat[1] * dx + smat[4] * dy + smat[7] * dz;
  const double lz = smat[2] * dx + smat[5] * dy + smat[8] * dz;
  const double speed = std::hypot(d->qvel[coral_dof], d->qvel[coral_dof + 1],
                                  d->qvel[coral_dof + 2]);
  EXPECT_LE(std::fabs(lx), ssize[0]) << "L1 Coral escaped trough, lx=" << lx;
  EXPECT_LE(std::fabs(ly), ssize[1]) << "L1 Coral escaped trough, ly=" << ly;
  EXPECT_LE(std::fabs(lz), ssize[2]) << "L1 Coral escaped trough, lz=" << lz;
  EXPECT_LT(speed, kMaxPipeSpeedMps) << "L1 Coral did not settle";
}

// REQ-DEV-38, REQ-R2: Reserve hollow Coral released at blue_coral_station_0
// slides endwise down the official 35-deg chute into the field.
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
  const mjtNum* smat = d->site_xmat + 9 * site;
  std::array<mjtNum, 4> q_site{};
  mju_mat2Quat(q_site.data(), smat);
  // Rotate +90 deg about +Y so the Coral lies along the chute and arrives
  // endwise, matching Reefscape2025Rules::FeedStations.
  const double half_pi_4 = 0.25 * std::numbers::pi;
  const std::array<mjtNum, 4> q_y90 = {std::cos(half_pi_4), 0.0,
                                       std::sin(half_pi_4), 0.0};
  d->qpos[qp + 0] = spos[0];
  d->qpos[qp + 1] = spos[1];
  d->qpos[qp + 2] = spos[2];
  mju_mulQuat(d->qpos + qp + 3, q_site.data(), q_y90.data());
  std::fill_n(d->qvel + dof, 6, 0.0);
  mj_forward(m, d.get());

  constexpr double kSlideDurationS = 0.90;
  constexpr double kMaxFieldXM = 7.874;
  constexpr double kMaxFieldYM = 3.326;
  const int steps =
      static_cast<int>(std::lround(kSlideDurationS / m->opt.timestep));
  for (int s_idx = 0; s_idx < steps; ++s_idx) {
    mj_step(m, d.get());
  }
  for (int w = 0; w < mjNWARNING; ++w) {
    EXPECT_EQ(d->warning[w].number, 0) << "MuJoCo warning #" << w;
  }
  EXPECT_LT(d->qpos[qp + 0], kMaxFieldXM)
      << "station Coral fell behind wall instead of into field";
  EXPECT_LT(d->qpos[qp + 1], kMaxFieldYM)
      << "station Coral fell behind wall instead of into field";
}

}  // namespace
