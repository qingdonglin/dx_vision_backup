#include "planner.hpp"

#include <cmath>
#include <stdexcept>
#include <vector>

#include "tools/math_tools.hpp"
#include "tools/trajectory.hpp"
#include "tools/yaml.hpp"

using namespace std::chrono_literals;

namespace auto_aim
{
namespace
{
struct ClosestArmor
{
  Eigen::Vector4d xyza;
  std::size_t index;
};

double usable_bullet_speed(double bullet_speed)
{
  if (!std::isfinite(bullet_speed) || bullet_speed < 10 || bullet_speed > 25) return 22;
  return bullet_speed;
}

ClosestArmor closest_armor(const Target & target)
{
  const auto armors = target.armor_xyza_list();
  if (armors.empty()) throw std::runtime_error("Target has no armor!");
  std::size_t index = 0;
  for (std::size_t i = 1; i < armors.size(); ++i) {
    if (armors[i].head<2>().squaredNorm() < armors[index].head<2>().squaredNorm()) index = i;
  }
  return {armors[index], index};
}

// Shared by the MPC path and the frame-local preview. Preserve the existing
// single-step flight prediction; do not add the MPC horizon to the impact time.
double predict_flight(Target & target, double bullet_speed)
{
  const auto armor = closest_armor(target).xyza;
  const auto flight = tools::Trajectory(bullet_speed, armor.head<2>().norm(), armor.z());
  if (flight.unsolvable || !std::isfinite(flight.fly_time)) {
    throw std::runtime_error("Unsolvable bullet trajectory!");
  }
  target.predict(flight.fly_time);
  return flight.fly_time;
}
}  // namespace

Planner::Planner(const std::string & config_path)
{
  auto yaml = tools::load(config_path);
  
  // 读取距离相关的偏移量配置
  auto offset_list = tools::read<std::vector<std::vector<double>>>(yaml, "distance_offsets");
  for (const auto & offset : offset_list) {
    if (offset.size() == 3) {
      // 转换pitch偏移量为弧度
      distance_offsets_.emplace_back(offset[0], offset[1] / 57.3, offset[2] / 57.3);
    }
  }
  distance_offsets_orig_ = distance_offsets_;  // 保存原始表，供 reset 用
  // // 确保偏移量按距离升序排序
  // std::sort(distance_offsets_.begin(), distance_offsets_.end(), 
  //           [](const auto & a, const auto & b) { return std::get<0>(a) < std::get<0>(b); });

  fire_thresh_ = tools::read<double>(yaml, "fire_thresh");
  decision_speed_ = tools::read<double>(yaml, "decision_speed");
  high_speed_delay_time_ = tools::read<double>(yaml, "high_speed_delay_time");
  low_speed_delay_time_ = tools::read<double>(yaml, "low_speed_delay_time");

  setup_yaw_solver(config_path);
  setup_pitch_solver(config_path);
}

Plan Planner::plan(Target target, double bullet_speed)
{
  std::lock_guard<std::mutex> lock(plan_mutex_);
  bullet_speed = usable_bullet_speed(bullet_speed);

  // 2. Get trajectory
  double yaw0;
  Trajectory traj;
  try {
    predict_flight(target, bullet_speed);
    debug_xyza = closest_armor(target).xyza;
    yaw0 = aim(target, bullet_speed)(0);
    traj = get_trajectory(target, yaw0, bullet_speed);
  } catch (const std::exception & e) {
    tools::logger()->warn("Unsolvable target {:.2f}", bullet_speed);
    return {false};
  }

  // 3. Solve yaw
  Eigen::VectorXd x0(2);
  x0 << traj(0, 0), traj(1, 0);
  tiny_set_x0(yaw_solver_, x0);

  yaw_solver_->work->Xref = traj.block(0, 0, 2, HORIZON);
  tiny_solve(yaw_solver_);

  // 4. Solve pitch
  x0 << traj(2, 0), traj(3, 0);
  tiny_set_x0(pitch_solver_, x0);

  pitch_solver_->work->Xref = traj.block(2, 0, 2, HORIZON);
  tiny_solve(pitch_solver_);

  Plan plan;
  plan.control = true;

  plan.target_yaw = tools::limit_rad(traj(0, HALF_HORIZON) + yaw0);
  plan.target_pitch = traj(2, HALF_HORIZON);

  plan.yaw = tools::limit_rad(yaw_solver_->work->x(0, HALF_HORIZON) + yaw0);
  plan.yaw_vel = yaw_solver_->work->x(1, HALF_HORIZON);
  plan.yaw_acc = yaw_solver_->work->u(0, HALF_HORIZON);

  plan.pitch = pitch_solver_->work->x(0, HALF_HORIZON);
  plan.pitch_vel = pitch_solver_->work->x(1, HALF_HORIZON);
  plan.pitch_acc = pitch_solver_->work->u(0, HALF_HORIZON);

  auto shoot_offset_ = 2;
  plan.fire =
    std::hypot(
      traj(0, HALF_HORIZON + shoot_offset_) - yaw_solver_->work->x(0, HALF_HORIZON + shoot_offset_),
      traj(2, HALF_HORIZON + shoot_offset_) -
        pitch_solver_->work->x(0, HALF_HORIZON + shoot_offset_)) < fire_thresh_;
  return plan;
}

Plan Planner::plan(std::optional<Target> target, double bullet_speed)
{
  if (!target.has_value()) return {false}; //c++聚合初始化,plan的数据字段均为false或0

  double delay_time =
    std::abs(target->ekf_x()[7]) > decision_speed_ ? high_speed_delay_time_ : low_speed_delay_time_;

  auto future = std::chrono::steady_clock::now() + std::chrono::microseconds(int(delay_time * 1e6));

  target->predict(future);

  return plan(*target, bullet_speed);
}

AimPreview Planner::preview(
  Target target, double bullet_speed, std::chrono::steady_clock::time_point frame_time,
  std::chrono::steady_clock::time_point now) const
{
  AimPreview result;
  result.frame_age_s = tools::delta_time(now, frame_time);
  result.angular_velocity = target.ekf_x()[7];
  result.delay_s = std::abs(result.angular_velocity) > decision_speed_
                     ? high_speed_delay_time_ : low_speed_delay_time_;

  // Work only on this frame's Target copy. No MPC solver, shared debug state,
  // or calibration table is accessed by the drawing thread.
  try {
    const auto current_armors = target.armor_xyza_list();
    const auto future = now + std::chrono::microseconds(int(result.delay_s * 1e6));
    target.predict(future);
    result.fly_time_s = predict_flight(target, usable_bullet_speed(bullet_speed));
    const auto armor = closest_armor(target);
    result.xyza = armor.xyza;
    result.current_xyza = current_armors.at(armor.index);
    result.lead_time_s = result.frame_age_s + result.delay_s + result.fly_time_s;
    result.valid = result.xyza.allFinite() && result.current_xyza.allFinite();
  } catch (const std::exception &) {
    result.valid = false;
  }
  return result;
}

void Planner::setup_yaw_solver(const std::string & config_path)
{
  auto yaml = tools::load(config_path);
  auto max_yaw_acc = tools::read<double>(yaml, "max_yaw_acc");
  auto Q_yaw = tools::read<std::vector<double>>(yaml, "Q_yaw");
  auto R_yaw = tools::read<std::vector<double>>(yaml, "R_yaw");

  Eigen::MatrixXd A{{1, DT}, {0, 1}};
  Eigen::MatrixXd B{{0}, {DT}};
  Eigen::VectorXd f{{0, 0}};
  Eigen::Matrix<double, 2, 1> Q(Q_yaw.data());
  Eigen::Matrix<double, 1, 1> R(R_yaw.data());
  tiny_setup(&yaw_solver_, A, B, f, Q.asDiagonal(), R.asDiagonal(), 1.0, 2, 1, HORIZON, 0);

  Eigen::MatrixXd x_min = Eigen::MatrixXd::Constant(2, HORIZON, -1e17);
  Eigen::MatrixXd x_max = Eigen::MatrixXd::Constant(2, HORIZON, 1e17);
  Eigen::MatrixXd u_min = Eigen::MatrixXd::Constant(1, HORIZON - 1, -max_yaw_acc);
  Eigen::MatrixXd u_max = Eigen::MatrixXd::Constant(1, HORIZON - 1, max_yaw_acc);
  tiny_set_bound_constraints(yaw_solver_, x_min, x_max, u_min, u_max);

  yaw_solver_->settings->max_iter = 10;
}

void Planner::setup_pitch_solver(const std::string & config_path)
{
  auto yaml = tools::load(config_path);
  auto max_pitch_acc = tools::read<double>(yaml, "max_pitch_acc");
  auto Q_pitch = tools::read<std::vector<double>>(yaml, "Q_pitch");
  auto R_pitch = tools::read<std::vector<double>>(yaml, "R_pitch");

  Eigen::MatrixXd A{{1, DT}, {0, 1}};
  Eigen::MatrixXd B{{0}, {DT}};
  Eigen::VectorXd f{{0, 0}};
  Eigen::Matrix<double, 2, 1> Q(Q_pitch.data());
  Eigen::Matrix<double, 1, 1> R(R_pitch.data());
  tiny_setup(&pitch_solver_, A, B, f, Q.asDiagonal(), R.asDiagonal(), 1.0, 2, 1, HORIZON, 0);

  Eigen::MatrixXd x_min = Eigen::MatrixXd::Constant(2, HORIZON, -1e17);
  Eigen::MatrixXd x_max = Eigen::MatrixXd::Constant(2, HORIZON, 1e17);
  Eigen::MatrixXd u_min = Eigen::MatrixXd::Constant(1, HORIZON - 1, -max_pitch_acc);
  Eigen::MatrixXd u_max = Eigen::MatrixXd::Constant(1, HORIZON - 1, max_pitch_acc);
  tiny_set_bound_constraints(pitch_solver_, x_min, x_max, u_min, u_max);

  pitch_solver_->settings->max_iter = 10;
}

Eigen::Matrix<double, 2, 1> Planner::aim(const Target & target, double bullet_speed)
{
  const auto armor = closest_armor(target).xyza;
  const Eigen::Vector3d xyz = armor.head<3>();
  const auto min_dist = xyz.head<2>().norm();
  
  // 获取当前距离对应的偏移量
  auto [yaw_offset, pitch_offset] = get_offset_by_distance(min_dist);
  
  auto azim = std::atan2(xyz.y(), xyz.x());
  auto bullet_traj = tools::Trajectory(bullet_speed, min_dist, xyz.z());
  if (bullet_traj.unsolvable) throw std::runtime_error("Unsolvable bullet trajectory!");

  return {tools::limit_rad(azim + yaw_offset), -bullet_traj.pitch - pitch_offset};
}

Trajectory Planner::get_trajectory(Target & target, double yaw0, double bullet_speed)
{
  Trajectory traj;

  target.predict(-DT * (HALF_HORIZON + 1));
  auto yaw_pitch_last = aim(target, bullet_speed);

  target.predict(DT);  // [0] = -HALF_HORIZON * DT -> [HHALF_HORIZON] = 0
  auto yaw_pitch = aim(target, bullet_speed);

  for (int i = 0; i < HORIZON; i++) {
    target.predict(DT);
    auto yaw_pitch_next = aim(target, bullet_speed);

    auto yaw_vel = tools::limit_rad(yaw_pitch_next(0) - yaw_pitch_last(0)) / (2 * DT);
    auto pitch_vel = (yaw_pitch_next(1) - yaw_pitch_last(1)) / (2 * DT);

    traj.col(i) << tools::limit_rad(yaw_pitch(0) - yaw0), yaw_vel, yaw_pitch(1), pitch_vel;

    yaw_pitch_last = yaw_pitch;
    yaw_pitch = yaw_pitch_next;
  }

  return traj;
}

std::pair<double, double> Planner::get_offset_by_distance(double distance)
{
  if (distance_offsets_.empty()) {
    return {0.0, 0.0}; // 默认无偏移
  }
  
  // 如果距离小于最小配置距离，返回最小距离的偏移量
  if (distance <= std::get<0>(distance_offsets_.front())) {
    return {std::get<1>(distance_offsets_.front()), std::get<2>(distance_offsets_.front())};
  }
  
  // 如果距离大于最大配置距离，返回最大距离的偏移量
  if (distance >= std::get<0>(distance_offsets_.back())) {
    return {std::get<1>(distance_offsets_.back()), std::get<2>(distance_offsets_.back())};
  }
  
  // 在配置的距离区间内进行线性插值
  for (size_t i = 0; i < distance_offsets_.size() - 1; ++i) {
    double dist1 = std::get<0>(distance_offsets_[i]);
    double yaw1 = std::get<1>(distance_offsets_[i]);
    double pitch1 = std::get<2>(distance_offsets_[i]);
    
    double dist2 = std::get<0>(distance_offsets_[i + 1]);
    double yaw2 = std::get<1>(distance_offsets_[i + 1]);
    double pitch2 = std::get<2>(distance_offsets_[i + 1]);
    
    if (distance >= dist1 && distance <= dist2) {
      double ratio = (distance - dist1) / (dist2 - dist1);
      double yaw_offset = yaw1 + ratio * (yaw2 - yaw1);
      double pitch_offset = pitch1 + ratio * (pitch2 - pitch1);
      return {yaw_offset, pitch_offset};
    }
  }
  
  return {0.0, 0.0}; // 兜底返回
}
void Planner::adjust_near_yaw(double deg)
{
  {
    std::lock_guard<std::mutex> lock(plan_mutex_);
    if (distance_offsets_.empty()) return;
    std::get<1>(distance_offsets_.front()) += deg / 57.3;  // 表第一行(0.5m) yaw
  }
  print_current_offsets();
}

void Planner::adjust_near_pitch(double deg)
{
  {
    std::lock_guard<std::mutex> lock(plan_mutex_);
    if (distance_offsets_.empty()) return;
    std::get<2>(distance_offsets_.front()) += deg / 57.3;  // 表第一行(0.5m) pitch
  }
  print_current_offsets();
}

void Planner::adjust_far_yaw(double deg)
{
  {
    std::lock_guard<std::mutex> lock(plan_mutex_);
    if (distance_offsets_.size() < 2) return;
    std::get<1>(distance_offsets_.back()) += deg / 57.3;  // 表最后一行(2.5m) yaw
  }
  print_current_offsets();
}

void Planner::adjust_far_pitch(double deg)
{
  {
    std::lock_guard<std::mutex> lock(plan_mutex_);
    if (distance_offsets_.size() < 2) return;
    std::get<2>(distance_offsets_.back()) += deg / 57.3;  // 表最后一行(2.5m) pitch
  }
  print_current_offsets();
}

void Planner::reset_offsets()
{
  {
    std::lock_guard<std::mutex> lock(plan_mutex_);
    distance_offsets_ = distance_offsets_orig_;
  }
  print_current_offsets();
}

void Planner::print_current_offsets()
{
  std::lock_guard<std::mutex> lock(plan_mutex_);
  tools::logger()->info("--- distance_offsets (度) ---");
  for (size_t i = 0; i < distance_offsets_.size(); ++i) {
    const auto & [d, y, p] = distance_offsets_[i];
    tools::logger()->info("  [{}] dist={:.2f}m  yaw={:+.1f}  pitch={:+.1f}", i, d, y * 57.3, p * 57.3);
  }
}
}  // namespace auto_aim
