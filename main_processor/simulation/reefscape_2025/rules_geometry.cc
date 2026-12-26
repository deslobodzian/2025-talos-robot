#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "main_processor/simulation/reefscape_2025/rules_internal.h"
#include "talOS/simulation/mujoco/frc_match_rules.h"

namespace talos::simulation::mujoco::reefscape_internal {
namespace {

template <typename T>
T* At(T* array, int stride, int index) {
  return array + static_cast<std::ptrdiff_t>(stride) * index;
}

int FreeJointQposForBody(const mjModel& model, int body_id) {
  if (body_id <= 0 || model.body_jntnum[body_id] < 1) return -1;
  const int jnt = model.body_jntadr[body_id];
  if (jnt >= 0 && model.jnt_type[jnt] == mjJNT_FREE) {
    return model.jnt_qposadr[jnt];
  }
  return -1;
}

}  // namespace

[[noreturn]] void Refuse(const std::string& message) {
  throw std::invalid_argument(std::string(kRulesContext) + ": " + message);
}

int RangeNumeric(const mjModel& m, std::string_view range,
                 std::string_view what) {
  const std::string name = std::string(range) + "_" + std::string(what);
  const int id = mj_name2id(&m, mjOBJ_NUMERIC, name.c_str());
  if (id < 0) Refuse("the model has no numeric '" + name + "'");
  if (m.numeric_size[id] != 1) {
    Refuse("numeric '" + name + "' is not one integer in 0 to 65535");
  }
  const double value = m.numeric_data[m.numeric_adr[id]];
  if (!(value >= 0.0) || value > 65535.0 || value != std::floor(value)) {
    Refuse("numeric '" + name + "' is not one integer in 0 to 65535");
  }
  return static_cast<int>(value);
}

SiteVolume ReadWorldSiteVolume(const mjModel& model, const mjData& data,
                               const std::string& name, std::size_t alliance,
                               int level) {
  const int site = FindWorldSite(model, name, kRulesContext);
  const int type = model.site_type[site];
  if (type != mjGEOM_BOX && type != mjGEOM_CYLINDER) {
    Refuse("site '" + name + "' must be box or cylinder");
  }
  const mjtNum* pos = At(data.site_xpos, 3, site);
  const mjtNum* axes = At(data.site_xmat, 9, site);
  const mjtNum* size = At(model.site_size, 3, site);
  if (!AllFinite(pos, 3) || !AllFinite(axes, 9) || !AllFinite(size, 3)) {
    Refuse("site '" + name + "' has non-finite pose or size");
  }
  if (!(size[0] > 0.0) || !(size[1] > 0.0) ||
      (type == mjGEOM_BOX && !(size[2] > 0.0))) {
    Refuse("site '" + name + "' has non-positive dimensions");
  }
  SiteVolume v;
  v.alliance = alliance;
  v.level = level;
  v.type = type;
  std::copy_n(pos, 3, v.pos.begin());
  std::copy_n(axes, 9, v.axes.begin());
  std::copy_n(size, 3, v.size.begin());
  return v;
}

bool PointInVolume(const SiteVolume& v, const mjtNum* centre, double margin_m) {
  if (!AllFinite(centre, 3)) return false;
  const double dx = centre[0] - v.pos[0];
  const double dy = centre[1] - v.pos[1];
  const double dz = centre[2] - v.pos[2];
  const auto& r = v.axes;
  const double lx = r[0] * dx + r[3] * dy + r[6] * dz;
  const double ly = r[1] * dx + r[4] * dy + r[7] * dz;
  const double lz = r[2] * dx + r[5] * dy + r[8] * dz;
  if (!std::isfinite(lx) || !std::isfinite(ly) || !std::isfinite(lz)) {
    return false;
  }
  if (v.type == mjGEOM_BOX) {
    return std::fabs(lx) <= v.size[0] + margin_m &&
           std::fabs(ly) <= v.size[1] + margin_m &&
           std::fabs(lz) <= v.size[2] + margin_m;
  }
  // Cylinder: size[0] = radius, size[1] = half_length along local Z.
  const double rad = v.size[0] + margin_m;
  return std::fabs(lz) <= v.size[1] + margin_m &&
         lx * lx + ly * ly <= rad * rad;
}

void ReadFieldExtents(const mjModel& model, double& field_length_m,
                      double& field_width_m) {
  field_length_m = kDefaultFieldLengthM;
  field_width_m = kDefaultFieldWidthM;
  const int centre_site = mj_name2id(&model, mjOBJ_SITE, "field_centre");
  // A box at the origin with half the field's length and width.
  if (centre_site >= 0 && model.site_bodyid[centre_site] == 0) {
    const mjtNum* half = At(model.site_size, 3, centre_site);
    if (AllFinite(half, 2) && half[0] > 0.0 && half[1] > 0.0) {
      field_length_m = 2.0 * half[0];
      field_width_m = 2.0 * half[1];
    }
  }
}

void DiscoverScoringSitesAndStations(
    const mjModel& model, const mjData& data,
    std::vector<SiteVolume>& reef_sites,
    std::array<std::array<double, 2>, kAlliancesCount>& reef_centres,
    std::array<SiteVolume, kAlliancesCount>& processor_sites,
    std::array<SiteVolume, kAlliancesCount>& barge_sites,
    std::array<StationSite, kAlliancesCount * kStationsPerAlliance>& stations) {
  reef_sites.clear();
  reef_sites.reserve(static_cast<std::size_t>(kAlliancesCount * kReefFaces *
                                              (1 + 3 * kBranchesPerFace)));
  for (std::size_t a = 0; a < kAlliances.size(); ++a) {
    const std::string side(kAlliances[a]);
    const int reef_site = FindWorldSite(model, side + "_reef", kRulesContext);
    const mjtNum* rc = At(data.site_xpos, 3, reef_site);
    if (!AllFinite(rc, 2)) Refuse("non-finite reef centre");
    reef_centres[a] = {rc[0], rc[1]};

    for (int f = 0; f < kReefFaces; ++f) {
      reef_sites.push_back(ReadWorldSiteVolume(
          model, data, side + "_reef_l1_f" + std::to_string(f), a, 1));
      for (int lvl = 2; lvl <= kReefLevels; ++lvl) {
        for (const char* col : {"a", "b"}) {
          const std::string sname = side + "_reef_l" + std::to_string(lvl) +
                                    "_f" + std::to_string(f) + "_" + col;
          reef_sites.push_back(ReadWorldSiteVolume(model, data, sname, a, lvl));
        }
      }
    }

    processor_sites[a] =
        ReadWorldSiteVolume(model, data, side + "_processor_score", a, 0);
    barge_sites[a] =
        ReadWorldSiteVolume(model, data, side + "_barge_score", a, 0);

    for (int s = 0; s < kStationsPerAlliance; ++s) {
      const std::string st_name = side + "_coral_station_" + std::to_string(s);
      const int sid = FindWorldSite(model, st_name, kRulesContext);
      const mjtNum* sp = At(data.site_xpos, 3, sid);
      const mjtNum* sm = At(data.site_xmat, 9, sid);
      if (!AllFinite(sp, 3) || !AllFinite(sm, 9)) {
        Refuse("site '" + st_name + "' has non-finite pose");
      }
      std::array<double, 4> q_site{};
      mju_mat2Quat(q_site.data(), sm);
      // Rotate local +Z by +90 deg about +Y so Coral axis aligns with site +X.
      const double half_pi_4 = 0.25 * std::numbers::pi;
      const std::array<double, 4> q_y90 = {std::cos(half_pi_4), 0.0,
                                           std::sin(half_pi_4), 0.0};
      StationSite& st =
          stations[a * kStationsPerAlliance + static_cast<std::size_t>(s)];
      st.pos = {sp[0], sp[1], sp[2]};
      st.lateral = {sm[1], sm[4]};  // the site's +y, level along the opening
      mju_mulQuat(st.coral_quat.data(), q_site.data(), q_y90.data());
      st.cooldown_until_step = 0;
    }
  }
}

void DiscoverRobots(const mjModel& model, std::span<const BodyKind> body_kinds,
                    std::vector<RobotRef>& robots, int& primary_robot_body,
                    int& primary_robot_qpos) {
  robots.clear();
  primary_robot_body = -1;
  primary_robot_qpos = -1;
  for (const char* name : {"robot", "chassis"}) {
    const int id = mj_name2id(&model, mjOBJ_BODY, name);
    if (id > 0) {
      primary_robot_body = id;
      primary_robot_qpos = FreeJointQposForBody(model, id);
      robots.push_back({primary_robot_body, primary_robot_qpos,
                        primary_robot_qpos >= 0 ? model.body_dofadr[id] : -1});
      break;
    }
  }
  for (int b = 1; b < model.nbody; ++b) {
    if (b == primary_robot_body) continue;
    if (static_cast<std::size_t>(b) < body_kinds.size() &&
        body_kinds[static_cast<std::size_t>(b)] != BodyKind::kNone) {
      continue;
    }
    const int qp = FreeJointQposForBody(model, b);
    if (qp >= 0) {
      if (primary_robot_body < 0) {
        primary_robot_body = b;
        primary_robot_qpos = qp;
      }
      robots.push_back({b, qp, model.body_dofadr[b]});
    }
  }
}

bool IsOutOfBounds(const mjtNum* pos, double field_length_m,
                   double field_width_m) {
  if (!AllFinite(pos, 3)) return true;
  if (pos[2] < kOobMinZM || pos[2] > kOobMaxZM) return true;
  return std::fabs(pos[0]) > 0.5 * field_length_m + kOobMarginXyM ||
         std::fabs(pos[1]) > 0.5 * field_width_m + kOobMarginXyM;
}

void SelectOobReturnSlot(const mjData& data, int robot_body, int robot_qpos,
                         std::span<const std::array<double, 2>> reef_centres,
                         std::span<const PieceBody> corals,
                         std::span<const PieceStatus> coral_status,
                         std::span<const PieceBody> algae,
                         std::span<const PieceStatus> algae_status,
                         double clearance_r_m, std::size_t& slot_cursor,
                         double& target_x, double& target_y) {
  constexpr std::size_t kTotalSlots =
      static_cast<std::size_t>(kOobGridCols) * kOobGridRows;
  // About the field centre, the origin.
  constexpr double cx_m = 0.0;
  constexpr double cy_m = 0.0;
  const double x0_m = cx_m - 0.5 * (kOobGridCols - 1) * kOobGridPitchM;
  const double y0_m = cy_m - 0.5 * (kOobGridRows - 1) * kOobGridPitchM;
  const double min_robot_sq = kRobotClearanceM * kRobotClearanceM;
  const double min_reef_sq = kReefClearanceRadiusM * kReefClearanceRadiusM;
  const double min_piece_sq = (2.0 * clearance_r_m) * (2.0 * clearance_r_m);

  double rx_m = 0.0;
  double ry_m = 0.0;
  bool has_robot_xy = false;
  if (robot_body >= 0) {
    const mjtNum* rq = (robot_qpos >= 0) ? (data.qpos + robot_qpos)
                                         : (data.xpos + 3 * robot_body);
    if (AllFinite(rq, 2)) {
      rx_m = rq[0];
      ry_m = rq[1];
      has_robot_xy = true;
    }
  }

  target_x = cx_m - kDefaultReturnOffsetXM;
  target_y = cy_m;
  for (std::size_t attempt = 0; attempt < kTotalSlots; ++attempt) {
    const std::size_t slot = (slot_cursor + attempt) % kTotalSlots;
    const int col = static_cast<int>(slot % kOobGridCols);
    const int row = static_cast<int>(slot / kOobGridCols);
    const double sx = x0_m + col * kOobGridPitchM;
    const double sy = y0_m + row * kOobGridPitchM;
    if (std::fabs(sx - cx_m) < kBargeCentreLineClearanceM) continue;
    if (has_robot_xy) {
      const double rdx = sx - rx_m;
      const double rdy = sy - ry_m;
      if (rdx * rdx + rdy * rdy < min_robot_sq) continue;
    }
    bool near_reef = false;
    for (const auto& rc : reef_centres) {
      const double rdx = sx - rc[0];
      const double rdy = sy - rc[1];
      if (rdx * rdx + rdy * rdy < min_reef_sq) {
        near_reef = true;
        break;
      }
    }
    if (near_reef) continue;

    bool clear = true;
    for (std::size_t j = 0; j < corals.size(); ++j) {
      if (coral_status[j] != PieceStatus::kInPlay) continue;
      const mjtNum* p = data.qpos + corals[j].qpos;
      if (!AllFinite(p, 3)) continue;
      if ((p[0] - sx) * (p[0] - sx) + (p[1] - sy) * (p[1] - sy) <
          min_piece_sq) {
        clear = false;
        break;
      }
    }
    if (!clear) continue;
    for (std::size_t j = 0; j < algae.size(); ++j) {
      if (algae_status[j] != PieceStatus::kInPlay) continue;
      const mjtNum* p = data.qpos + algae[j].qpos;
      if (!AllFinite(p, 3)) continue;
      if ((p[0] - sx) * (p[0] - sx) + (p[1] - sy) * (p[1] - sy) <
          min_piece_sq) {
        clear = false;
        break;
      }
    }
    if (clear) {
      target_x = sx;
      target_y = sy;
      slot_cursor = (slot + 1) % kTotalSlots;
      break;
    }
  }
}

}  // namespace talos::simulation::mujoco::reefscape_internal
