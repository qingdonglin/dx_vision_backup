#ifndef AUTO_AIM__PLANNER_HPP
#define AUTO_AIM__PLANNER_HPP

#include <yaml-cpp/yaml.h>

#include <Eigen/Dense>
#include <chrono>
#include <list>
#include <memory>
#include <mutex>
#include <optional>
#include <tuple>
#include <vector>

#include "tasks/auto_aim/target.hpp"
#include "tinympc/tiny_api.hpp"

namespace auto_aim
{
constexpr double DT = 0.01;
constexpr int HALF_HORIZON = 50;
constexpr int HORIZON = HALF_HORIZON * 2;

using Trajectory = Eigen::Matrix<double, 4, HORIZON>;  // yaw, yaw_vel, pitch, pitch_vel

// Geometry preview for one camera frame, before yaw/pitch calibration offsets.
struct AimPreview
{
  bool valid = false;
  bool assumed_speed = false;
  double speed_mps = 0;
  Eigen::Vector4d xyza = Eigen::Vector4d::Zero();
  Eigen::Vector4d current_xyza = Eigen::Vector4d::Zero();  // same plate at frame time
  double frame_age_s = 0;
  double delay_s = 0;
  double fly_time_s = 0;
  double lead_time_s = 0;
  double angular_velocity = 0;
};

struct Plan
{
  bool control{};
  bool fire{};
  bool converged{};
  float target_yaw{};
  float target_pitch{};
  float yaw{};
  float yaw_vel{};
  float yaw_acc{};
  float pitch{};
  float pitch_vel{};
  float pitch_acc{};
  double armor_distance{};  // Horizontal lookup distance (m) at the reference sample, for Plot.
};

class Planner
{
public:
  Eigen::Vector4d debug_xyza = Eigen::Vector4d::Zero();  // legacy, planning thread only
  explicit Planner(const std::string & config_path);
  // Original fallback for prediction and tracking. A substitute never authorizes firing.
  static double debug_speed(double speed);
  bool auto_fire() const { return auto_fire_; }

  Plan plan(Target target, double bullet_speed);
  Plan plan(std::optional<Target> target, double bullet_speed);
  AimPreview preview(
    Target target, double bullet_speed, std::chrono::steady_clock::time_point frame_time,
    std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now()) const;
  // ===== 按键动态调参（distance_offsets 表）=====
  void adjust_near_yaw(double deg);    // 改表第一行的 yaw
  void adjust_near_pitch(double deg);  // 改表第一行的 pitch
  void adjust_far_yaw(double deg);     // 改表最后一行的 yaw
  void adjust_far_pitch(double deg);   // 改表最后一行的 pitch
  void reset_offsets();                // 恢复 yaml 原始表值
  void print_current_offsets();        // 打印整张表（度）
private:
  // Keep each MPC solve and each keyboard calibration update consistent.
  std::mutex plan_mutex_;
  // 距离相关的偏移量配置，格式：distance -> (yaw_offset, pitch_offset)
  std::vector<std::tuple<double, double, double>> distance_offsets_;
  std::vector<std::tuple<double, double, double>> distance_offsets_orig_;  // reset 用原始副本
  bool auto_fire_ = false;
  double fire_thresh_;
  double low_speed_delay_time_, high_speed_delay_time_, decision_speed_;

  struct SolverDeleter
  {
    void operator()(TinySolver * solver) const;
  };
  using SolverPtr = std::unique_ptr<TinySolver, SolverDeleter>;
  SolverPtr yaw_solver_, pitch_solver_;

  static SolverPtr make_solver(const YAML::Node & yaml, const std::string & axis);

  // 根据距离计算插值后的偏移量
  std::pair<double, double> get_offset_by_distance(double distance);

  struct AimSample
  {
    double yaw, pitch, armor_distance;
  };
  AimSample aim(const Target & target, double bullet_speed);
  Trajectory get_trajectory(
    Target & target, double yaw0, double bullet_speed, double & center_distance);
};

}  // namespace auto_aim

#endif  // AUTO_AIM__PLANNER_HPP
