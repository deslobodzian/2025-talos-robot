#include "main_processor/simulation/reefscape_2025/rules.h"

#include <mujoco/mujoco.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "main_processor/simulation/reefscape_2025/rules_internal.h"
#include "talOS/simulation/mujoco/frc_match_rules.h"
#include "talOS/simulation/mujoco/world_rules.h"

namespace talos::simulation::mujoco {

namespace {

using reefscape_internal::BodyKind;
using reefscape_internal::DiscoverRobots;
using reefscape_internal::DiscoverScoringSitesAndStations;
using reefscape_internal::IsOutOfBounds;
using reefscape_internal::kAlliancesCount;
using reefscape_internal::kBlueAlliance;
using reefscape_internal::kDefaultFieldLengthM;
using reefscape_internal::kDefaultFieldWidthM;
using reefscape_internal::kRedAlliance;
using reefscape_internal::kReefLevels;
using reefscape_internal::kRulesContext;
using reefscape_internal::kStationsPerAlliance;
using reefscape_internal::PieceStatus;
using reefscape_internal::PointInVolume;
using reefscape_internal::RangeNumeric;
using reefscape_internal::ReadFieldExtents;
using reefscape_internal::Refuse;
using reefscape_internal::RobotRef;
using reefscape_internal::SelectOobReturnSlot;
using reefscape_internal::SiteVolume;
using reefscape_internal::StationSite;

constexpr int kPieceIndexWidth = 2;

// 2025 FRC REEFSCAPE timing: 15 s Auto + 135 s Teleop.
constexpr uint64_t kAutoDurationUs = 15 * kMicrosPerSecond;
constexpr uint64_t kTeleopDurationUs = 135 * kMicrosPerSecond;

// 2025 REEFSCAPE scoring points (Auto vs Teleop).
constexpr std::array<uint32_t, kReefLevels> kAutoCoralPoints = {3, 4, 6, 7};
constexpr std::array<uint32_t, kReefLevels> kTeleopCoralPoints = {2, 3, 4, 5};
constexpr uint32_t kProcessorPoints = 6;
constexpr uint32_t kBargePoints = 4;

// Coral scoring & settlement thresholds.
constexpr double kCoralSettleSpeedMps = 0.50;
constexpr double kCoralUnlatchMarginM = 0.05;

// Reef Algae strip detection threshold (displacement from cradle centre).
constexpr double kAlgaeStripDisplacementM = 0.25;

// Coral Station reserve feed timing, clearance, and robot proximity gate.
// Human player feeds once the robot docks within 1.05 m of the chute site
// (dock pose is ~0.76 m) rather than dropping early into empty air during
// approach.
constexpr double kStationFeedIntervalS = 1.5;
constexpr double kStationClearanceRadiusM = 0.45;
constexpr double kStationFeedRangeM = 1.05;
// The player lets go once the robot has all but stopped: a Coral takes about a
// second to slide down, and would land beside a robot still on its way in.
constexpr double kStationFeedMaxRobotSpeedMps = 0.25;
// How far along the opening from its middle a Coral still clears both posts.
constexpr double kStationFeedHalfSpanM = 0.80;

// Out-of-bounds return lift above floor plane.
constexpr double kReturnLiftM = 0.001;

// Off-field parking row for scored Algae, beyond the Blue wall's corner.
constexpr double kParkBeyondXM = 2.0;
constexpr double kParkBeyondYM = 2.5;
constexpr double kParkPitchM = 0.45;
constexpr double kParkZM = 0.25;

constexpr std::array<std::string_view, 3> kCoralRanges = {
    "coral_blue_mark", "coral_red_mark", "coral_reserve"};
constexpr std::array<std::string_view, 4> kAlgaeRanges = {
    "algae_blue_reef", "algae_red_reef", "algae_blue_mark", "algae_red_mark"};
constexpr std::string_view kCoralReserveRange = "coral_reserve";

// Contact bits of the pieces' `grip` geoms, which only a claw touches
// (generate_field.py CORAL_GRIP_CONTYPE, ALGAE_GRIP_CONTYPE).
constexpr int kGripContypes = 32 | 64;

constexpr int kFreeJointQposSize = 7;
constexpr int kFreeJointDofSize = 6;
constexpr int kQuatWOffset = 3;

template <typename T>
T* At(T* array, int stride, int index) {
  return array + static_cast<std::ptrdiff_t>(stride) * index;
}

class Reefscape2025RulesImpl final : public Reefscape2025Rules {
 public:
  explicit Reefscape2025RulesImpl(const GameOptions& options)
      : seed_(options.seed),
        clock_(MatchTimingConfig{kAutoDurationUs, kTeleopDurationUs}) {}

  void Attach(const mjModel& model, mjData& data) override;
  bool ObserveMatch(const MatchInput& input) override {
    clock_.Advance(input);
    return true;
  }
  bool AfterStep(mjModel& model, mjData& data, uint64_t step,
                 const MatchInput& input) override;
#ifdef TALOS_WORLD_RULES_HAS_RESET
  void Reset(const mjModel& model, mjData& data, uint64_t seed = 0) override;
#endif
  std::string_view failure() const override { return {}; }
  void Report(::sim::MatchState& match) const override;
  Reefscape2025MatchSnapshot reefscape_match_snapshot() const override;
  FmsReport Fms() const override { return clock_.Fms(); }

  bool InPlay(int body) const override {
    if (body < 0 || static_cast<std::size_t>(body) >= body_kind_idx_.size()) {
      return true;
    }
    const auto [kind, idx] = body_kind_idx_[static_cast<std::size_t>(body)];
    if (kind == BodyKind::kCoral) {
      return coral_status_[static_cast<std::size_t>(idx)] ==
             PieceStatus::kInPlay;
    }
    if (kind == BodyKind::kAlgae) {
      return algae_status_[static_cast<std::size_t>(idx)] ==
             PieceStatus::kInPlay;
    }
    return true;
  }
  bool IsBodyCarriedByRobot(int body_id) const noexcept override {
    return body_id > 0 && static_cast<std::size_t>(body_id) < touch_.size() &&
           touch_[static_cast<std::size_t>(body_id)].gripped;
  }

 private:
  // What a piece's contacts of the last step were with.
  struct PieceTouch {
    bool robot{false};    // any part of a robot
    bool gripped{false};  // a robot's claw
    bool field{false};    // carpet or field structure
  };

  bool IsPiece(int body_id) const {
    return body_kind_idx_[static_cast<std::size_t>(body_id)].first !=
           BodyKind::kNone;
  }
  void UpdateTouch(const mjModel& model, const mjData& data);
  // Held off the field by the rollers.
  bool IsPieceHeld(int body_id) const {
    const PieceTouch& t = touch_[static_cast<std::size_t>(body_id)];
    return t.gripped && !t.field;
  }
  // The manual scores no piece an alliance's robot still touches.
  bool IsTouchedByRobot(int body_id) const {
    return touch_[static_cast<std::size_t>(body_id)].robot;
  }
  void PlacePreload(mjData& data, std::size_t preload);
  void UnlatchCoral(std::size_t k);
  void LatchCoral(std::size_t k, int site_idx, bool is_auto);
  void ScoreAlgae(mjData& data, std::size_t k, std::size_t alliance,
                  bool is_processor, bool is_auto);
  void FeedStations(mjData& data, uint64_t step);
  void RecoverOutOfBounds(mjData& data);
  void ReturnPieceToField(mjData& data, int qpos, int dof, double z_m,
                          double clearance_r_m);
  void RefreshCounts();

  uint64_t seed_{0};
  FrcMatchClock clock_{MatchTimingConfig{kAutoDurationUs, kTeleopDurationUs}};

  double field_length_m_{kDefaultFieldLengthM};
  double field_width_m_{kDefaultFieldWidthM};
  double coral_radius_m_{0.0};
  double coral_half_length_m_{0.0};
  double algae_radius_m_{0.0};

  std::vector<PieceBody> corals_;
  std::vector<PieceStatus> coral_status_;
  std::vector<int> coral_scored_site_;
  std::vector<uint8_t> coral_scored_auto_;
  std::vector<std::array<double, kFreeJointQposSize>> coral_init_qpos_;

  std::vector<PieceBody> algae_;
  std::vector<PieceStatus> algae_status_;
  std::vector<uint8_t> algae_stripped_;
  std::vector<std::array<double, kFreeJointQposSize>> algae_init_qpos_;
  std::vector<std::pair<BodyKind, int>> body_kind_idx_;

  int coral_reserve_first_{0};
  int coral_reserve_count_{0};
  int algae_blue_reef_first_{0};
  int algae_blue_reef_count_{0};
  int algae_red_reef_first_{0};
  int algae_red_reef_count_{0};

  std::vector<SiteVolume> reef_sites_;
  std::vector<int> reef_site_occupant_;  // coral index or -1
  std::array<SiteVolume, kAlliancesCount> processor_sites_{};
  std::array<SiteVolume, kAlliancesCount> barge_sites_{};
  std::array<std::array<double, 2>, kAlliancesCount> reef_centres_{};

  std::array<StationSite, kAlliancesCount * kStationsPerAlliance> stations_{};
  uint64_t station_interval_steps_{1};

  std::array<int, kDefaultMaxPreloads> preload_site_ids_{};
  std::size_t preload_count_{0};
  int robot_body_{-1};
  int robot_qpos_{-1};
  std::vector<RobotRef> robots_;
  std::vector<uint8_t> is_robot_root_;  // by body id
  std::vector<PieceTouch> touch_;       // by body id
  std::size_t oob_slot_cursor_{0};

  std::array<uint32_t, kAlliancesCount> points_{0, 0};
  std::array<uint32_t, kAlliancesCount> auto_points_{0, 0};
  std::array<std::array<uint32_t, kReefLevels>, kAlliancesCount>
      coral_counts_{};
  std::array<uint32_t, kAlliancesCount> processor_counts_{0, 0};
  std::array<uint32_t, kAlliancesCount> barge_counts_{0, 0};
  std::array<uint32_t, kAlliancesCount> algae_stripped_counts_{0, 0};
  uint32_t in_play_count_{0};
  uint16_t held_coral_count_{0};
  uint16_t held_algae_count_{0};
  uint32_t oob_returned_count_{0};
};

void Reefscape2025RulesImpl::Attach(const mjModel& model, mjData& data) {
  int coral_count = 0;
  int coral_reserve_first = 0;
  int coral_reserve_count = 0;
  for (const std::string_view range : kCoralRanges) {
    const int first = RangeNumeric(model, range, "first");
    const int size = RangeNumeric(model, range, "count");
    if (size > 0) coral_count = std::max(coral_count, first + size);
    if (range == kCoralReserveRange) {
      coral_reserve_first = first;
      coral_reserve_count = size;
    }
  }
  int algae_count = 0;
  int algae_blue_reef_first = 0;
  int algae_blue_reef_count = 0;
  int algae_red_reef_first = 0;
  int algae_red_reef_count = 0;
  for (const std::string_view range : kAlgaeRanges) {
    const int first = RangeNumeric(model, range, "first");
    const int size = RangeNumeric(model, range, "count");
    if (size > 0) algae_count = std::max(algae_count, first + size);
    if (range == "algae_blue_reef") {
      algae_blue_reef_first = first;
      algae_blue_reef_count = size;
    } else if (range == "algae_red_reef") {
      algae_red_reef_first = first;
      algae_red_reef_count = size;
    }
  }

  PieceBodies coral_bodies = FindPieceBodies(model, "coral_", coral_count,
                                             kPieceIndexWidth, kRulesContext);
  PieceBodies algae_bodies = FindPieceBodies(model, "algae_", algae_count,
                                             kPieceIndexWidth, kRulesContext);

  double coral_radius_m = coral_bodies.radius_m;
  double coral_half_length_m = coral_bodies.radius_m;
  if (!coral_bodies.pieces.empty()) {
    const int geom_id = model.body_geomadr[coral_bodies.pieces[0].body_id];
    const mjtNum* gsize = At(model.geom_size, 3, geom_id);
    if (model.geom_type[geom_id] == mjGEOM_CYLINDER && gsize[0] > 0.0 &&
        gsize[1] > 0.0) {
      coral_radius_m = gsize[0];
      coral_half_length_m = gsize[1];
    }
  }
  double algae_radius_m = algae_bodies.radius_m;
  if (!algae_bodies.pieces.empty()) {
    const int geom_id = model.body_geomadr[algae_bodies.pieces[0].body_id];
    const mjtNum* gsize = At(model.geom_size, 3, geom_id);
    if (model.geom_type[geom_id] == mjGEOM_SPHERE && gsize[0] > 0.0) {
      algae_radius_m = gsize[0];
    }
  }

  double field_length_m = kDefaultFieldLengthM;
  double field_width_m = kDefaultFieldWidthM;
  ReadFieldExtents(model, field_length_m, field_width_m);

  std::vector<SiteVolume> reef_sites;
  std::array<std::array<double, 2>, kAlliancesCount> reef_centres{};
  std::array<SiteVolume, kAlliancesCount> processor_sites{};
  std::array<SiteVolume, kAlliancesCount> barge_sites{};
  std::array<StationSite, kAlliancesCount * kStationsPerAlliance> stations{};
  DiscoverScoringSitesAndStations(model, data, reef_sites, reef_centres,
                                  processor_sites, barge_sites, stations);

  const uint64_t station_interval_steps =
      ComputeDelaySteps(model, kStationFeedIntervalS, kRulesContext);

  std::vector<std::array<double, kFreeJointQposSize>> coral_init(
      coral_bodies.pieces.size());
  for (std::size_t i = 0; i < coral_bodies.pieces.size(); ++i) {
    const mjtNum* q = data.qpos + coral_bodies.pieces[i].qpos;
    if (!AllFinite(q, kFreeJointQposSize)) Refuse("non-finite initial coral");
    std::copy_n(q, kFreeJointQposSize, coral_init[i].begin());
  }
  std::vector<std::array<double, kFreeJointQposSize>> algae_init(
      algae_bodies.pieces.size());
  for (std::size_t i = 0; i < algae_bodies.pieces.size(); ++i) {
    const mjtNum* q = data.qpos + algae_bodies.pieces[i].qpos;
    if (!AllFinite(q, kFreeJointQposSize)) Refuse("non-finite initial algae");
    std::copy_n(q, kFreeJointQposSize, algae_init[i].begin());
  }

  std::vector<PieceStatus> coral_status(coral_bodies.pieces.size(),
                                        PieceStatus::kInPlay);
  for (int k = coral_reserve_first;
       k < coral_reserve_first + coral_reserve_count; ++k) {
    coral_status[static_cast<std::size_t>(k)] = PieceStatus::kReserve;
  }
  std::vector<PieceStatus> algae_status(algae_bodies.pieces.size(),
                                        PieceStatus::kInPlay);

  std::vector<BodyKind> body_kinds(static_cast<std::size_t>(model.nbody),
                                   BodyKind::kNone);
  std::vector<std::pair<BodyKind, int>> body_kind_idx(
      static_cast<std::size_t>(model.nbody), {BodyKind::kNone, -1});
  for (std::size_t i = 0; i < coral_bodies.pieces.size(); ++i) {
    const auto b = static_cast<std::size_t>(coral_bodies.pieces[i].body_id);
    body_kinds[b] = BodyKind::kCoral;
    body_kind_idx[b] = {BodyKind::kCoral, static_cast<int>(i)};
  }
  for (std::size_t i = 0; i < algae_bodies.pieces.size(); ++i) {
    const auto b = static_cast<std::size_t>(algae_bodies.pieces[i].body_id);
    body_kinds[b] = BodyKind::kAlgae;
    body_kind_idx[b] = {BodyKind::kAlgae, static_cast<int>(i)};
  }

  const std::span<const PieceBody> reserve_span =
      coral_reserve_count > 0
          ? std::span<const PieceBody>(coral_bodies.pieces)
                .subspan(static_cast<std::size_t>(coral_reserve_first),
                         static_cast<std::size_t>(coral_reserve_count))
          : std::span<const PieceBody>{};
  const std::size_t placed =
      PlacePreloads(model, data, reserve_span, kDefaultMaxPreloads, "preload_",
                    kRulesContext);
  std::array<int, kDefaultMaxPreloads> preload_site_ids{};
  preload_site_ids.fill(-1);
  for (std::size_t i = 0; i < placed; ++i) {
    coral_status[static_cast<std::size_t>(coral_reserve_first) + i] =
        PieceStatus::kInPlay;
    preload_site_ids[i] = mj_name2id(&model, mjOBJ_SITE,
                                     ("preload_" + std::to_string(i)).c_str());
  }

  std::vector<RobotRef> robots;
  int robot_body = -1;
  int robot_qpos = -1;
  DiscoverRobots(model, body_kinds, robots, robot_body, robot_qpos);

  field_length_m_ = field_length_m;
  field_width_m_ = field_width_m;
  coral_radius_m_ = coral_radius_m;
  coral_half_length_m_ = coral_half_length_m;
  algae_radius_m_ = algae_radius_m;

  corals_ = std::move(coral_bodies.pieces);
  coral_status_ = std::move(coral_status);
  coral_scored_site_.assign(corals_.size(), -1);
  coral_scored_auto_.assign(corals_.size(), 0);
  coral_init_qpos_ = std::move(coral_init);

  algae_ = std::move(algae_bodies.pieces);
  algae_status_ = std::move(algae_status);
  algae_stripped_.assign(algae_.size(), 0);
  algae_init_qpos_ = std::move(algae_init);
  body_kind_idx_ = std::move(body_kind_idx);

  coral_reserve_first_ = coral_reserve_first;
  coral_reserve_count_ = coral_reserve_count;
  algae_blue_reef_first_ = algae_blue_reef_first;
  algae_blue_reef_count_ = algae_blue_reef_count;
  algae_red_reef_first_ = algae_red_reef_first;
  algae_red_reef_count_ = algae_red_reef_count;

  reef_sites_ = std::move(reef_sites);
  reef_site_occupant_.assign(reef_sites_.size(), -1);
  processor_sites_ = processor_sites;
  barge_sites_ = barge_sites;
  reef_centres_ = reef_centres;
  stations_ = stations;
  station_interval_steps_ = station_interval_steps;

  preload_site_ids_ = preload_site_ids;
  preload_count_ = placed;
  robot_body_ = robot_body;
  robot_qpos_ = robot_qpos;
  robots_ = std::move(robots);
  is_robot_root_.assign(static_cast<std::size_t>(model.nbody), 0);
  for (const RobotRef& robot : robots_) {
    is_robot_root_[static_cast<std::size_t>(model.body_rootid[robot.body_id])] =
        1;
  }
  touch_.assign(static_cast<std::size_t>(model.nbody), PieceTouch{});
  for (std::size_t i = 0; i < preload_count_; ++i) PlacePreload(data, i);
  oob_slot_cursor_ = 0;

  points_ = {0, 0};
  auto_points_ = {0, 0};
  coral_counts_ = {};
  processor_counts_ = {0, 0};
  barge_counts_ = {0, 0};
  algae_stripped_counts_ = {0, 0};
  oob_returned_count_ = 0;
  clock_.Reset();
  RefreshCounts();
}

void Reefscape2025RulesImpl::UpdateTouch(const mjModel& model,
                                         const mjData& data) {
  std::fill(touch_.begin(), touch_.end(), PieceTouch{});
  for (int i = 0; i < data.ncon; ++i) {
    const mjContact& contact = data.contact[i];
    if (contact.exclude != 0) continue;
    for (int side = 0; side < 2; ++side) {
      const int piece_geom = contact.geom[side];
      const int other_geom = contact.geom[1 - side];
      if (piece_geom < 0 || other_geom < 0) continue;
      const int piece = model.geom_bodyid[piece_geom];
      if (!IsPiece(piece)) continue;
      PieceTouch& touch = touch_[static_cast<std::size_t>(piece)];
      const int root = model.body_rootid[model.geom_bodyid[other_geom]];
      if (root == 0) {
        touch.field = true;
      } else if (is_robot_root_[static_cast<std::size_t>(root)] != 0) {
        touch.robot = true;
        touch.gripped |= (model.geom_contype[piece_geom] & kGripContypes) != 0;
      }
    }
  }
}

// Lays the preloaded Coral along the site's z axis; PlacePreloads sets only its
// position.
void Reefscape2025RulesImpl::PlacePreload(mjData& data, std::size_t preload) {
  const int site = preload_site_ids_[preload];
  if (site < 0) return;
  const PieceBody& coral =
      corals_[static_cast<std::size_t>(coral_reserve_first_) + preload];
  const mjtNum* pos = At(data.site_xpos, 3, site);
  ParkPiece(data, coral.qpos, coral.dof, pos[0], pos[1], pos[2]);
  mju_mat2Quat(data.qpos + coral.qpos + kQuatWOffset,
               At(data.site_xmat, 9, site));
}

void Reefscape2025RulesImpl::UnlatchCoral(std::size_t k) {
  const int site_idx = coral_scored_site_[k];
  if (site_idx < 0 ||
      static_cast<std::size_t>(site_idx) >= reef_sites_.size()) {
    coral_scored_site_[k] = -1;
    coral_scored_auto_[k] = 0;
    return;
  }
  const SiteVolume& site = reef_sites_[static_cast<std::size_t>(site_idx)];
  const std::size_t alliance = site.alliance;
  const std::size_t lvl_idx = static_cast<std::size_t>(site.level - 1);
  const bool was_auto = coral_scored_auto_[k] != 0;
  const uint32_t pts =
      was_auto ? kAutoCoralPoints[lvl_idx] : kTeleopCoralPoints[lvl_idx];
  if (points_[alliance] >= pts) points_[alliance] -= pts;
  if (was_auto && auto_points_[alliance] >= pts) auto_points_[alliance] -= pts;
  if (coral_counts_[alliance][lvl_idx] > 0) {
    --coral_counts_[alliance][lvl_idx];
  }
  if (reef_site_occupant_[static_cast<std::size_t>(site_idx)] ==
      static_cast<int>(k)) {
    reef_site_occupant_[static_cast<std::size_t>(site_idx)] = -1;
  }
  coral_scored_site_[k] = -1;
  coral_scored_auto_[k] = 0;
}

void Reefscape2025RulesImpl::LatchCoral(std::size_t k, int site_idx,
                                        bool is_auto) {
  const SiteVolume& site = reef_sites_[static_cast<std::size_t>(site_idx)];
  const std::size_t alliance = site.alliance;
  const std::size_t lvl_idx = static_cast<std::size_t>(site.level - 1);
  const uint32_t pts =
      is_auto ? kAutoCoralPoints[lvl_idx] : kTeleopCoralPoints[lvl_idx];
  coral_scored_site_[k] = site_idx;
  coral_scored_auto_[k] = is_auto ? 1 : 0;
  if (site.level >= 2) {
    reef_site_occupant_[static_cast<std::size_t>(site_idx)] =
        static_cast<int>(k);
  }
  points_[alliance] += pts;
  if (is_auto) auto_points_[alliance] += pts;
  ++coral_counts_[alliance][lvl_idx];
}

void Reefscape2025RulesImpl::ScoreAlgae(mjData& data, std::size_t k,
                                        std::size_t alliance, bool is_processor,
                                        bool is_auto) {
  algae_status_[k] = PieceStatus::kScoredParked;
  const uint32_t pts = is_processor ? kProcessorPoints : kBargePoints;
  points_[alliance] += pts;
  if (is_auto) auto_points_[alliance] += pts;
  if (is_processor) {
    ++processor_counts_[alliance];
  } else {
    ++barge_counts_[alliance];
  }
  ParkPiece(data, algae_[k].qpos, algae_[k].dof,
            0.5 * field_length_m_ + kParkBeyondXM +
                static_cast<double>(k) * kParkPitchM,
            0.5 * field_width_m_ + kParkBeyondYM, kParkZM);
}

void Reefscape2025RulesImpl::FeedStations(mjData& data, uint64_t step) {
  if (robots_.empty()) return;
  const double clear_sq = kStationClearanceRadiusM * kStationClearanceRadiusM;
  const double range_sq = kStationFeedRangeM * kStationFeedRangeM;
  for (std::size_t s = 0; s < stations_.size(); ++s) {
    StationSite& st = stations_[s];
    if (step < st.cooldown_until_step) continue;

    // The human player feeds in front of the robot, anywhere along the opening.
    std::array<double, 3> feed = st.pos;
    bool robot_in_range = false;
    for (const RobotRef& r : robots_) {
      const mjtNum* rp =
          (r.qpos >= 0) ? (data.qpos + r.qpos) : (data.xpos + 3 * r.body_id);
      if (!AllFinite(rp, 2)) continue;
      if (r.dof >= 0 && !(std::hypot(data.qvel[r.dof], data.qvel[r.dof + 1]) <=
                          kStationFeedMaxRobotSpeedMps)) {
        continue;
      }
      const double along =
          std::clamp((rp[0] - st.pos[0]) * st.lateral[0] +
                         (rp[1] - st.pos[1]) * st.lateral[1],
                     -kStationFeedHalfSpanM, kStationFeedHalfSpanM);
      feed = {st.pos[0] + along * st.lateral[0],
              st.pos[1] + along * st.lateral[1], st.pos[2]};
      const double dx = rp[0] - feed[0];
      const double dy = rp[1] - feed[1];
      if (dx * dx + dy * dy <= range_sq) {
        robot_in_range = true;
        break;
      }
    }
    if (!robot_in_range) continue;

    bool occupied = false;
    for (std::size_t k = 0; k < corals_.size(); ++k) {
      if (coral_status_[k] != PieceStatus::kInPlay) continue;
      const mjtNum* p = data.qpos + corals_[k].qpos;
      if (!AllFinite(p, 3)) continue;
      const double dx = p[0] - feed[0];
      const double dy = p[1] - feed[1];
      const double dz = p[2] - feed[2];
      const double dist_sq = dx * dx + dy * dy + dz * dz;
      // Nor does the player feed a robot that already has a Coral.
      if (dist_sq < clear_sq ||
          (dist_sq < range_sq && IsPieceHeld(corals_[k].body_id))) {
        occupied = true;
        break;
      }
    }
    if (occupied) continue;

    int next_coral = -1;
    for (int k = coral_reserve_first_;
         k < coral_reserve_first_ + coral_reserve_count_; ++k) {
      if (coral_status_[static_cast<std::size_t>(k)] == PieceStatus::kReserve) {
        next_coral = k;
        break;
      }
    }
    if (next_coral < 0) return;

    const auto idx = static_cast<std::size_t>(next_coral);
    mjtNum* q = data.qpos + corals_[idx].qpos;
    q[0] = feed[0];
    q[1] = feed[1];
    q[2] = feed[2];
    q[kQuatWOffset] = st.coral_quat[0];
    q[kQuatWOffset + 1] = st.coral_quat[1];
    q[kQuatWOffset + 2] = st.coral_quat[2];
    q[kQuatWOffset + 3] = st.coral_quat[3];
    std::fill_n(data.qvel + corals_[idx].dof, kFreeJointDofSize, 0.0);
    coral_status_[idx] = PieceStatus::kInPlay;
    st.cooldown_until_step = step + station_interval_steps_;
  }
}

void Reefscape2025RulesImpl::ReturnPieceToField(mjData& data, int qpos, int dof,
                                                double z_m,
                                                double clearance_r_m) {
  double target_x = 0.0;
  double target_y = 0.0;
  SelectOobReturnSlot(data, robot_body_, robot_qpos_, reef_centres_, corals_,
                      coral_status_, algae_, algae_status_, clearance_r_m,
                      oob_slot_cursor_, target_x, target_y);
  ParkPiece(data, qpos, dof, target_x, target_y, z_m + kReturnLiftM);
}

void Reefscape2025RulesImpl::RecoverOutOfBounds(mjData& data) {
  for (std::size_t k = 0; k < corals_.size(); ++k) {
    if (coral_status_[k] != PieceStatus::kInPlay) continue;
    const mjtNum* pos = data.qpos + corals_[k].qpos;
    if (!IsOutOfBounds(pos, field_length_m_, field_width_m_)) continue;
    if (coral_scored_site_[k] >= 0) UnlatchCoral(k);
    ReturnPieceToField(data, corals_[k].qpos, corals_[k].dof,
                       coral_half_length_m_, coral_radius_m_);
    ++oob_returned_count_;
  }
  for (std::size_t k = 0; k < algae_.size(); ++k) {
    if (algae_status_[k] != PieceStatus::kInPlay) continue;
    const mjtNum* pos = data.qpos + algae_[k].qpos;
    if (!IsOutOfBounds(pos, field_length_m_, field_width_m_)) continue;
    ReturnPieceToField(data, algae_[k].qpos, algae_[k].dof, algae_radius_m_,
                       algae_radius_m_);
    ++oob_returned_count_;
  }
}

void Reefscape2025RulesImpl::RefreshCounts() {
  uint32_t in_play = 0;
  uint16_t held_coral = 0;
  uint16_t held_algae = 0;
  for (std::size_t i = 0; i < corals_.size(); ++i) {
    if (coral_status_[i] == PieceStatus::kInPlay) ++in_play;
    if (IsPieceHeld(corals_[i].body_id)) ++held_coral;
  }
  for (std::size_t i = 0; i < algae_.size(); ++i) {
    if (algae_status_[i] == PieceStatus::kInPlay) ++in_play;
    if (IsPieceHeld(algae_[i].body_id)) ++held_algae;
  }
  in_play_count_ = in_play;
  held_coral_count_ = held_coral;
  held_algae_count_ = held_algae;
}

bool Reefscape2025RulesImpl::AfterStep(mjModel& model, mjData& data,
                                       uint64_t step, const MatchInput& input) {
  UpdateTouch(model, data);
  clock_.Advance(input);
  const MatchPhase phase = clock_.phase();
  const bool scoring_period =
      (phase == MatchPhase::kAuto || phase == MatchPhase::kTeleop);
  const bool is_auto = (phase == MatchPhase::kAuto);

  // 1. Reef Coral L1-L4 scoring (latch once per scored Coral until removed).
  for (std::size_t k = 0; k < corals_.size(); ++k) {
    if (coral_status_[k] != PieceStatus::kInPlay) continue;
    const mjtNum* pos = data.qpos + corals_[k].qpos;
    if (coral_scored_site_[k] >= 0) {
      const SiteVolume& site =
          reef_sites_[static_cast<std::size_t>(coral_scored_site_[k])];
      if (!PointInVolume(site, pos, kCoralUnlatchMarginM)) {
        UnlatchCoral(k);
      }
      continue;
    }
    if (!scoring_period) continue;
    if (IsTouchedByRobot(corals_[k].body_id)) continue;
    const mjtNum* vel = data.qvel + corals_[k].dof;
    if (!AllFinite(vel, 6)) continue;
    const double speed_sq = vel[0] * vel[0] + vel[1] * vel[1] + vel[2] * vel[2];
    if (speed_sq >= kCoralSettleSpeedMps * kCoralSettleSpeedMps) continue;

    for (std::size_t s = 0; s < reef_sites_.size(); ++s) {
      const SiteVolume& site = reef_sites_[s];
      if (site.level >= 2 && reef_site_occupant_[s] >= 0) continue;
      if (PointInVolume(site, pos, 0.0)) {
        LatchCoral(k, static_cast<int>(s), is_auto);
        break;
      }
    }
  }

  // 2. Reef Algae strip detection (during enabled Auto/Teleop).
  if (scoring_period && input.enabled) {
    const double disp_sq = kAlgaeStripDisplacementM * kAlgaeStripDisplacementM;
    auto check_strip = [&](int first, int count, std::size_t alliance) {
      for (int i = first; i < first + count; ++i) {
        const auto idx = static_cast<std::size_t>(i);
        if (idx >= algae_.size() || algae_stripped_[idx]) continue;
        const mjtNum* p = data.qpos + algae_[idx].qpos;
        if (!AllFinite(p, 3)) continue;
        const double dx = p[0] - algae_init_qpos_[idx][0];
        const double dy = p[1] - algae_init_qpos_[idx][1];
        const double dz = p[2] - algae_init_qpos_[idx][2];
        if (dx * dx + dy * dy + dz * dz > disp_sq) {
          algae_stripped_[idx] = 1;
          ++algae_stripped_counts_[alliance];
        }
      }
    };
    check_strip(algae_blue_reef_first_, algae_blue_reef_count_, kBlueAlliance);
    check_strip(algae_red_reef_first_, algae_red_reef_count_, kRedAlliance);
  }

  // 3. Algae Processor (6 pts) & Barge Net (4 pts) scoring.
  if (scoring_period) {
    for (std::size_t k = 0; k < algae_.size(); ++k) {
      if (algae_status_[k] != PieceStatus::kInPlay) continue;
      if (IsTouchedByRobot(algae_[k].body_id)) continue;
      const mjtNum* pos = data.qpos + algae_[k].qpos;
      for (std::size_t a = 0; a < kAlliancesCount; ++a) {
        if (PointInVolume(processor_sites_[a], pos, 0.0)) {
          ScoreAlgae(data, k, a, true, is_auto);
          break;
        }
        if (PointInVolume(barge_sites_[a], pos, 0.0)) {
          ScoreAlgae(data, k, a, false, is_auto);
          break;
        }
      }
    }
  }

  // 4. Coral Station reserve release while enabled & robot near station.
  if (scoring_period && input.enabled) {
    FeedStations(data, step);
  }

  // 5. Out-of-bounds piece recovery.
  RecoverOutOfBounds(data);

  RefreshCounts();
  return true;
}

#ifdef TALOS_WORLD_RULES_HAS_RESET
void Reefscape2025RulesImpl::Reset(const mjModel& /*model*/, mjData& data,
                                   uint64_t /*seed*/) {
  for (std::size_t i = 0; i < corals_.size(); ++i) {
    std::copy_n(coral_init_qpos_[i].begin(), kFreeJointQposSize,
                data.qpos + corals_[i].qpos);
    std::fill_n(data.qvel + corals_[i].dof, kFreeJointDofSize, 0.0);
    coral_status_[i] = PieceStatus::kInPlay;
    coral_scored_site_[i] = -1;
    coral_scored_auto_[i] = 0;
  }
  for (int k = coral_reserve_first_;
       k < coral_reserve_first_ + coral_reserve_count_; ++k) {
    coral_status_[static_cast<std::size_t>(k)] = PieceStatus::kReserve;
  }
  for (std::size_t i = 0; i < algae_.size(); ++i) {
    std::copy_n(algae_init_qpos_[i].begin(), kFreeJointQposSize,
                data.qpos + algae_[i].qpos);
    std::fill_n(data.qvel + algae_[i].dof, kFreeJointDofSize, 0.0);
    algae_status_[i] = PieceStatus::kInPlay;
    algae_stripped_[i] = 0;
  }
  std::fill(reef_site_occupant_.begin(), reef_site_occupant_.end(), -1);
  for (StationSite& st : stations_) st.cooldown_until_step = 0;

  for (std::size_t i = 0; i < preload_count_; ++i) {
    PlacePreload(data, i);
    coral_status_[static_cast<std::size_t>(coral_reserve_first_) + i] =
        PieceStatus::kInPlay;
  }
  std::fill(touch_.begin(), touch_.end(), PieceTouch{});

  points_ = {0, 0};
  auto_points_ = {0, 0};
  coral_counts_ = {};
  processor_counts_ = {0, 0};
  barge_counts_ = {0, 0};
  algae_stripped_counts_ = {0, 0};
  oob_slot_cursor_ = 0;
  oob_returned_count_ = 0;
  clock_.Reset();
  RefreshCounts();
}
#endif

void Reefscape2025RulesImpl::Report(::sim::MatchState& match) const {
  clock_.PopulateMatchState(match, points_[kBlueAlliance],
                            points_[kRedAlliance],
                            static_cast<uint16_t>(in_play_count_));
}

Reefscape2025MatchSnapshot Reefscape2025RulesImpl::reefscape_match_snapshot()
    const {
  return Reefscape2025MatchSnapshot{
      .blue_auto_points = auto_points_[kBlueAlliance],
      .red_auto_points = auto_points_[kRedAlliance],
      .blue_coral_l1_count = coral_counts_[kBlueAlliance][0],
      .blue_coral_l2_count = coral_counts_[kBlueAlliance][1],
      .blue_coral_l3_count = coral_counts_[kBlueAlliance][2],
      .blue_coral_l4_count = coral_counts_[kBlueAlliance][3],
      .red_coral_l1_count = coral_counts_[kRedAlliance][0],
      .red_coral_l2_count = coral_counts_[kRedAlliance][1],
      .red_coral_l3_count = coral_counts_[kRedAlliance][2],
      .red_coral_l4_count = coral_counts_[kRedAlliance][3],
      .blue_processor_count = processor_counts_[kBlueAlliance],
      .red_processor_count = processor_counts_[kRedAlliance],
      .blue_barge_count = barge_counts_[kBlueAlliance],
      .red_barge_count = barge_counts_[kRedAlliance],
      .blue_reef_algae_stripped_count = algae_stripped_counts_[kBlueAlliance],
      .red_reef_algae_stripped_count = algae_stripped_counts_[kRedAlliance],
      .held_coral_count = held_coral_count_,
      .held_algae_count = held_algae_count_,
      .oob_returned_count = oob_returned_count_,
  };
}

}  // namespace

std::unique_ptr<Reefscape2025Rules> MakeReefscape2025Rules(
    const GameOptions& options) {
  return std::make_unique<Reefscape2025RulesImpl>(options);
}

std::unique_ptr<GameRules> MakeGatewayGameRules(const GameOptions& options) {
  return MakeReefscape2025Rules(options);
}

}  // namespace talos::simulation::mujoco
