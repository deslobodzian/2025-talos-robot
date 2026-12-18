#ifndef MAIN_PROCESSOR_SIMULATION_REEFSCAPE_2025_RULES_INTERNAL_H_
#define MAIN_PROCESSOR_SIMULATION_REEFSCAPE_2025_RULES_INTERNAL_H_

#include <mujoco/mujoco.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "talOS/simulation/mujoco/frc_match_rules.h"

namespace talos::simulation::mujoco::reefscape_internal {

inline constexpr std::string_view kRulesContext = "reefscape_2025 rules";
inline constexpr int kAlliancesCount = 2;
inline constexpr std::size_t kBlueAlliance = 0;
inline constexpr std::size_t kRedAlliance = 1;
inline constexpr std::array<std::string_view, kAlliancesCount> kAlliances = {
    "blue", "red"};

inline constexpr int kReefLevels = 4;
inline constexpr int kReefFaces = 6;
inline constexpr int kBranchesPerFace = 2;
inline constexpr int kStationsPerAlliance = 2;

inline constexpr double kDefaultFieldLengthM = 17.548225;
inline constexpr double kDefaultFieldWidthM = 8.0518;
inline constexpr double kOobMarginXyM = 0.50;
inline constexpr double kOobMinZM = -0.25;
inline constexpr double kOobMaxZM = 6.00;
inline constexpr double kRobotClearanceM = 0.85;
inline constexpr double kReefClearanceRadiusM = 1.15;
inline constexpr double kBargeCentreLineClearanceM = 0.45;
inline constexpr int kOobGridCols = 6;
inline constexpr int kOobGridRows = 12;
inline constexpr double kOobGridPitchM = 0.45;
inline constexpr double kDefaultReturnOffsetXM = 1.5;

enum class BodyKind : uint8_t { kNone = 0, kCoral = 1, kAlgae = 2 };

enum class PieceStatus : uint8_t {
  kInPlay,
  kReserve,
  kScoredParked,
};

struct SiteVolume {
  std::size_t alliance{kBlueAlliance};
  int level{0};  // 1..4 for Reef Coral sites; 0 otherwise.
  int type{mjGEOM_BOX};
  std::array<double, 3> pos{};
  std::array<double, 9> axes{};  // row-major site_xmat (local to world).
  std::array<double, 3> size{};
};

struct StationSite {
  std::array<double, 3> pos{};
  std::array<double, 4> coral_quat{1.0, 0.0, 0.0, 0.0};
  uint64_t cooldown_until_step{0};
};

struct RobotRef {
  int body_id{-1};
  int qpos{-1};
};

[[noreturn]] void Refuse(const std::string& message);

int RangeNumeric(const mjModel& m, std::string_view range,
                 std::string_view what);

SiteVolume ReadWorldSiteVolume(const mjModel& model, const mjData& data,
                               const std::string& name, std::size_t alliance,
                               int level);

bool PointInVolume(const SiteVolume& v, const mjtNum* centre, double margin_m);

void ReadFieldExtents(const mjModel& model, const mjData& data,
                      double& field_length_m, double& field_width_m);

void DiscoverScoringSitesAndStations(
    const mjModel& model, const mjData& data,
    std::vector<SiteVolume>& reef_sites,
    std::array<std::array<double, 2>, kAlliancesCount>& reef_centres,
    std::array<SiteVolume, kAlliancesCount>& processor_sites,
    std::array<SiteVolume, kAlliancesCount>& barge_sites,
    std::array<StationSite, kAlliancesCount * kStationsPerAlliance>& stations);

void DiscoverRobots(const mjModel& model, std::span<const BodyKind> body_kinds,
                    std::vector<RobotRef>& robots, int& primary_robot_body,
                    int& primary_robot_qpos);

bool IsOutOfBounds(const mjtNum* pos, double field_length_m,
                   double field_width_m);

void SelectOobReturnSlot(const mjData& data, double field_length_m,
                         double field_width_m, int robot_body, int robot_qpos,
                         std::span<const std::array<double, 2>> reef_centres,
                         std::span<const PieceBody> corals,
                         std::span<const PieceStatus> coral_status,
                         std::span<const PieceBody> algae,
                         std::span<const PieceStatus> algae_status,
                         double clearance_r_m, std::size_t& slot_cursor,
                         double& target_x, double& target_y);

}  // namespace talos::simulation::mujoco::reefscape_internal

#endif  // MAIN_PROCESSOR_SIMULATION_REEFSCAPE_2025_RULES_INTERNAL_H_
