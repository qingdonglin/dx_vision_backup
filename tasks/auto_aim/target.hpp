#ifndef AUTO_AIM__TARGET_HPP
#define AUTO_AIM__TARGET_HPP

#include <Eigen/Dense>
#include <chrono>
#include <optional>
#include <queue>
#include <string>
#include <vector>

#include "armor.hpp"
#include "tools/extended_kalman_filter.hpp"

namespace auto_aim
{

// One value snapshot per target. Copies sent to MPC keep their own frame's parameters.
struct EkfNoise
{
  double q_accel = 100.0;
  double q_angular_accel = 400.0;
  double r_yaw = 4e-3;
  double r_pitch = 4e-3;
  double r_distance_base = 1.0;
  double r_distance_scale = 1.0;
  double r_angle_base = 9e-2;
  double r_angle_scale = 1.0;
};

class Target
{
public:
  ArmorName name = ArmorName::not_armor;
  ArmorType armor_type = ArmorType::small;
  ArmorPriority priority = ArmorPriority::fifth;
  bool jumped = false;
  int last_id = 0;  // debug only

  Target() = default;
  Target(
    const Armor & armor, std::chrono::steady_clock::time_point t, double radius, int armor_num,
    Eigen::VectorXd P0_dig);
  Target(double x, double vyaw, double radius, double h);

  void predict(std::chrono::steady_clock::time_point t);
  void predict(double dt);
  bool update(const Armor & armor);
  // Match a frame against a single predicted state before applying any corrections.
  bool update_frame(const std::vector<const Armor *> & observations, double max_distance);
  std::chrono::steady_clock::time_point timestamp() const { return t_; }
  void set_ekf_noise(const EkfNoise & noise)
  {
    if (armor_num_ == 4) noise_ = noise;
  }

  Eigen::VectorXd ekf_x() const;
  const tools::ExtendedKalmanFilter & ekf() const;
  std::vector<Eigen::Vector4d> armor_xyza_list() const;

  bool diverged() const;

  bool convergened();

  bool isinit = false;

  bool checkinit();

private:
  friend class Planner;
  // The planner owns a disposable copy and only consumes x, never the covariance.
  void advance_preview_state(double dt);
  void apply_motion_constraint();
  EkfNoise noise_;
  int armor_num_ = 0;
  int switch_count_ = 0;
  int update_count_ = 0;
  bool is_switch_ = false, is_converged_ = false;

  tools::ExtendedKalmanFilter ekf_;
  std::chrono::steady_clock::time_point t_;

  bool update_ypda(const Armor & armor, int id);  // yaw pitch distance angle

  Eigen::Vector3d h_armor_xyz(const Eigen::VectorXd & x, int id) const;
  Eigen::MatrixXd h_jacobian(const Eigen::VectorXd & x, int id) const;
};

}  // namespace auto_aim

#endif  // AUTO_AIM__TARGET_HPP
