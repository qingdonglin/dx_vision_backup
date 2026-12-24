#ifndef AUTO_AIM__AIMER_HPP
#define AUTO_AIM__AIMER_HPP

#include <Eigen/Dense>
#include <array>
#include <chrono>
#include <list>
#include <optional>
#include <utility>
#include <vector>

#include "io/cboard.hpp"
#include "io/command.hpp"
#include "io/gimbal/gimbal.hpp"
#include "target.hpp"

namespace auto_aim
{

struct AimPoint
{
  bool valid = false;
  Eigen::Vector4d xyza = Eigen::Vector4d::Zero();
};

class Aimer
{
public:
  AimPoint debug_aim_point;
  explicit Aimer(const std::string & config_path);
  // Read on the calling thread immediately after aim(). Zero indicates no lookup.
  double armor_distance() const { return armor_distance_; }
  io::Command aim(
    std::list<Target> targets, std::chrono::steady_clock::time_point timestamp, double bullet_speed,
    bool to_now = true);

  io::Command aim(
    std::list<Target> targets, std::chrono::steady_clock::time_point timestamp, double bullet_speed,
    io::ShootMode shoot_mode, bool to_now = true);

private:
  double armor_distance_ = 0.0;
  double yaw_offset_;
  std::optional<double> left_yaw_offset_, right_yaw_offset_;
  double pitch_offset_;
  // [horizontal distance in metres, yaw offset in radians, pitch offset in radians].
  std::vector<std::array<double, 3>> distance_offsets_;
  double comming_angle_;
  double leaving_angle_;
  double lock_id_ = -1;
  double high_speed_delay_time_;
  double low_speed_delay_time_;
  double decision_speed_;

  AimPoint choose_aim_point(const Target & target);
  std::pair<double, double> get_offset_by_distance(double distance) const;
};

}  // namespace auto_aim

#endif  // AUTO_AIM__AIMER_HPP
