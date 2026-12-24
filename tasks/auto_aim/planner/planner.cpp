#include "planner.hpp"

#include <algorithm>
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

bool valid_speed(double speed) { return std::isfinite(speed) && speed >= 10 && speed <= 25; }

double nonnegative(const YAML::Node & yaml, const std::string & key)
{
  const auto value = yaml[key].as<double>();
  if (!std::isfinite(value) || value < 0) throw std::invalid_argument("Invalid " + key);
  return value;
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
  const auto yaml = YAML::LoadFile(config_path);
  if (yaml["auto_fire"]) auto_fire_ = yaml["auto_fire"].as<bool>();
  const auto offsets = yaml["distance_offsets"].as<std::vector<std::vector<double>>>();
  for (const auto & row : offsets) {
    if (
      row.size() != 3 ||
      !std::all_of(row.begin(), row.end(), [](double v) { return std::isfinite(v); }) ||
      row[0] < 0 || (!distance_offsets_.empty() && row[0] <= std::get<0>(distance_offsets_.back())))
      throw std::invalid_argument(
        "distance_offsets requires [m, yaw, pitch] in increasing distance order");
    distance_offsets_.emplace_back(row[0], row[1] / 57.3, row[2] / 57.3);
  }
  if (distance_offsets_.empty()) throw std::invalid_argument("Empty distance_offsets");
  distance_offsets_orig_ = distance_offsets_;
  fire_thresh_ = nonnegative(yaml, "fire_thresh");
  decision_speed_ = nonnegative(yaml, "decision_speed");
  high_speed_delay_time_ = nonnegative(yaml, "high_speed_delay_time");
  low_speed_delay_time_ = nonnegative(yaml, "low_speed_delay_time");
  if (std::max(high_speed_delay_time_, low_speed_delay_time_) > 1)
    throw std::invalid_argument("MPC delays are measured in seconds, expected [0, 1]");
  yaw_solver_ = make_solver(yaml, "yaw");
  pitch_solver_ = make_solver(yaml, "pitch");
  tools::logger()->info("[MPC] auto_fire={} (startup setting)", auto_fire_);
}

double Planner::debug_speed(double speed)
{
  return valid_speed(speed) ? speed : 22.0;  // Preserve the original debug fallback.
}

Plan Planner::plan(Target target, double bullet_speed)
{
  std::lock_guard<std::mutex> lock(plan_mutex_);
  if (!valid_speed(bullet_speed) || target.diverged()) return {};

  // 2. Get trajectory
  Plan plan;
  double yaw0;
  Trajectory traj;
  try {
    predict_flight(target, bullet_speed);
    debug_xyza = closest_armor(target).xyza;
    yaw0 = aim(target, bullet_speed).yaw;
    traj = get_trajectory(target, yaw0, bullet_speed, plan.armor_distance);
  } catch (const std::exception & e) {
    tools::logger()->warn("Unsolvable target {:.2f}", bullet_speed);
    return {false};
  }

  if (!traj.allFinite() || !std::isfinite(yaw0)) return {};

  // 3. Solve yaw
  Eigen::VectorXd x0(2);
  x0 << traj(0, 0), traj(1, 0);
  if (tiny_set_x0(yaw_solver_.get(), x0) != 0) return {};

  yaw_solver_->work->Xref = traj.block(0, 0, 2, HORIZON);
  const bool yaw_ok = tiny_solve(yaw_solver_.get()) == 0 && yaw_solver_->solution->solved;

  // 4. Solve pitch
  x0 << traj(2, 0), traj(3, 0);
  if (tiny_set_x0(pitch_solver_.get(), x0) != 0) return {};

  pitch_solver_->work->Xref = traj.block(2, 0, 2, HORIZON);
  const bool pitch_ok = tiny_solve(pitch_solver_.get()) == 0 && pitch_solver_->solution->solved;

  plan.converged = yaw_ok && pitch_ok;
  plan.control = plan.converged;

  plan.target_yaw = tools::limit_rad(traj(0, HALF_HORIZON) + yaw0);
  plan.target_pitch = traj(2, HALF_HORIZON);

  plan.yaw = tools::limit_rad(yaw_solver_->work->x(0, HALF_HORIZON) + yaw0);
  plan.yaw_vel = yaw_solver_->work->x(1, HALF_HORIZON);
  plan.yaw_acc = yaw_solver_->work->u(0, HALF_HORIZON);

  plan.pitch = pitch_solver_->work->x(0, HALF_HORIZON);
  plan.pitch_vel = pitch_solver_->work->x(1, HALF_HORIZON);
  plan.pitch_acc = pitch_solver_->work->u(0, HALF_HORIZON);

  if (
    !std::isfinite(plan.target_yaw) || !std::isfinite(plan.target_pitch) ||
    !std::isfinite(plan.yaw) || !std::isfinite(plan.yaw_vel) || !std::isfinite(plan.yaw_acc) ||
    !std::isfinite(plan.pitch) || !std::isfinite(plan.pitch_vel) || !std::isfinite(plan.pitch_acc))
    return {};
  constexpr int shoot_offset_ = 2;
  plan.fire =
    auto_fire_ && plan.converged &&
    std::hypot(
      traj(0, HALF_HORIZON + shoot_offset_) - yaw_solver_->work->x(0, HALF_HORIZON + shoot_offset_),
      traj(2, HALF_HORIZON + shoot_offset_) -
        pitch_solver_->work->x(0, HALF_HORIZON + shoot_offset_)) < fire_thresh_;
  return plan;
}

Plan Planner::plan(std::optional<Target> target, double bullet_speed)
{
  if (!target || target->diverged() || !valid_speed(bullet_speed)) return {};
  const auto now = std::chrono::steady_clock::now();
  const auto age = now - target->timestamp();
  if (age < 0ms || age >= 100ms) return {};

  double delay_time =
    std::abs(target->ekf().x[7]) > decision_speed_ ? high_speed_delay_time_ : low_speed_delay_time_;

  auto future = now + std::chrono::microseconds(int(delay_time * 1e6));

  target->predict(future);

  auto result = plan(std::move(*target), bullet_speed);
  if (std::chrono::steady_clock::now() - now + age >= 100ms) return {};
  return result;
}

AimPreview Planner::preview(
  Target target, double bullet_speed, std::chrono::steady_clock::time_point frame_time,
  std::chrono::steady_clock::time_point now) const
{
  AimPreview result;
  if (target.diverged() || now < frame_time) return result;
  result.assumed_speed = !valid_speed(bullet_speed);
  result.speed_mps = debug_speed(bullet_speed);
  bullet_speed = result.speed_mps;
  result.frame_age_s = tools::delta_time(now, frame_time);
  result.angular_velocity = target.ekf().x[7];
  result.delay_s = std::abs(result.angular_velocity) > decision_speed_
                     ? high_speed_delay_time_ : low_speed_delay_time_;

  // Work only on this frame's Target copy. No MPC solver, shared debug state,
  // or calibration table is accessed by the drawing thread.
  try {
    const auto current_armors = target.armor_xyza_list();
    const auto future = now + std::chrono::microseconds(int(result.delay_s * 1e6));
    target.predict(future);
    result.fly_time_s = predict_flight(target, bullet_speed);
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

void Planner::SolverDeleter::operator()(TinySolver * solver) const
{
  delete solver->solution;
  delete solver->cache;
  delete solver->settings;
  delete solver->work;
  delete solver;
}

Planner::SolverPtr Planner::make_solver(const YAML::Node & yaml, const std::string & axis)
{
  const double limit = nonnegative(yaml, "max_" + axis + "_acc");
  const auto q = yaml["Q_" + axis].as<std::vector<double>>();
  const auto r = yaml["R_" + axis].as<std::vector<double>>();
  if (
    limit <= 0 || q.size() != 2 || r.size() != 1 || !std::isfinite(q[0]) || !std::isfinite(q[1]) ||
    !std::isfinite(r[0]) || q[0] < 0 || q[1] < 0 || r[0] <= 0)
    throw std::invalid_argument("Invalid MPC weights or limit for " + axis);
  Eigen::MatrixXd A{{1, DT}, {0, 1}};
  Eigen::MatrixXd B{{0}, {DT}};
  Eigen::VectorXd f = Eigen::Vector2d::Zero();
  Eigen::Vector2d Q(q.data());
  Eigen::Matrix<double, 1, 1> R(r.data());
  TinySolver * raw = nullptr;
  const int status =
    tiny_setup(&raw, A, B, f, Q.asDiagonal(), R.asDiagonal(), 1.0, 2, 1, HORIZON, 0);
  SolverPtr solver(raw);
  if (status != 0 || !solver) throw std::runtime_error("MPC setup failed for " + axis);
  const Eigen::MatrixXd xmax = Eigen::MatrixXd::Constant(2, HORIZON, 1e17);
  const Eigen::MatrixXd umax = Eigen::MatrixXd::Constant(1, HORIZON - 1, limit);
  if (tiny_set_bound_constraints(raw, -xmax, xmax, -umax, umax) != 0)
    throw std::runtime_error("MPC bounds failed for " + axis);
  solver->settings->max_iter = 10;
  return solver;
}

Planner::AimSample Planner::aim(const Target & target, double bullet_speed)
{
  const auto armor = closest_armor(target).xyza;
  const Eigen::Vector3d xyz = armor.head<3>();
  const auto min_dist = xyz.head<2>().norm();
  
  // 获取当前距离对应的偏移量
  auto [yaw_offset, pitch_offset] = get_offset_by_distance(min_dist);
  
  auto azim = std::atan2(xyz.y(), xyz.x());
  auto bullet_traj = tools::Trajectory(bullet_speed, min_dist, xyz.z());
  if (bullet_traj.unsolvable) throw std::runtime_error("Unsolvable bullet trajectory!");

  return {tools::limit_rad(azim + yaw_offset), -bullet_traj.pitch - pitch_offset, min_dist};
}

Trajectory Planner::get_trajectory(
  Target & target, double yaw0, double bullet_speed, double & center_distance)
{
  Trajectory traj;

  target.advance_preview_state(-DT * (HALF_HORIZON + 1));
  auto last = aim(target, bullet_speed);

  target.advance_preview_state(DT);  // [0] = -HALF_HORIZON * DT -> [HHALF_HORIZON] = 0
  auto current = aim(target, bullet_speed);

  for (int i = 0; i < HORIZON; i++) {
    target.advance_preview_state(DT);
    const auto next = aim(target, bullet_speed);

    auto yaw_vel = tools::limit_rad(next.yaw - last.yaw) / (2 * DT);
    auto pitch_vel = (next.pitch - last.pitch) / (2 * DT);

    traj.col(i) << tools::limit_rad(current.yaw - yaw0), yaw_vel, current.pitch, pitch_vel;
    // The reference uses the current sample. The next one only supplies the derivative.
    if (i == HALF_HORIZON) center_distance = current.armor_distance;

    last = current;
    current = next;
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
    std::get<1>(distance_offsets_.front()) += deg / 57.3;  // 表第一行 yaw
  }
  print_current_offsets();
}

void Planner::adjust_near_pitch(double deg)
{
  {
    std::lock_guard<std::mutex> lock(plan_mutex_);
    if (distance_offsets_.empty()) return;
    std::get<2>(distance_offsets_.front()) += deg / 57.3;  // 表第一行 pitch
  }
  print_current_offsets();
}

void Planner::adjust_far_yaw(double deg)
{
  {
    std::lock_guard<std::mutex> lock(plan_mutex_);
    if (distance_offsets_.size() < 2) return;
    std::get<1>(distance_offsets_.back()) += deg / 57.3;  // 表最后一行 yaw
  }
  print_current_offsets();
}

void Planner::adjust_far_pitch(double deg)
{
  {
    std::lock_guard<std::mutex> lock(plan_mutex_);
    if (distance_offsets_.size() < 2) return;
    std::get<2>(distance_offsets_.back()) += deg / 57.3;  // 表最后一行 pitch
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
