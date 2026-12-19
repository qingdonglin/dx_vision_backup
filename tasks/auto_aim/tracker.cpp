#include "tracker.hpp"

#include <yaml-cpp/yaml.h>

#include <cmath>
#include <numeric>
#include <stdexcept>
#include <tuple>

#include "tools/logger.hpp"
#include "tools/math_tools.hpp"

namespace auto_aim
{
namespace
{
// Parse a complete group before publishing it. A partial save must not mix old and new values.
EkfNoise parse_noise(const YAML::Node & root)
{
  const auto group = root["ekf_noise"];
  if (!group.IsMap() || group.size() != 8)
    throw std::invalid_argument("ekf_noise must contain exactly eight fields");
  auto read = [&](const char * key, bool positive = false) {
    const auto node = group[key];
    const double value = node.as<double>();
    if (!std::isfinite(value) || value < 0 || (positive && value == 0))
      throw std::invalid_argument(std::string("invalid ekf_noise.") + key);
    return value;
  };
  EkfNoise noise;
  noise.q_accel = read("q_accel");
  noise.q_angular_accel = read("q_angular_accel");
  noise.r_yaw = read("r_yaw", true);
  noise.r_pitch = read("r_pitch", true);
  noise.r_distance_base = read("r_distance_base", true);
  noise.r_distance_scale = read("r_distance_scale");
  noise.r_angle_base = read("r_angle_base", true);
  noise.r_angle_scale = read("r_angle_scale");
  return noise;
}

void apply_noise(const YAML::Node & root, EkfNoise & current)
{
  current = parse_noise(root);
  tools::logger()->info(
    "[Tracker] ekf_noise applied: Q(accel={}, angular_accel={}) "
    "R(yaw={}, pitch={}, distance_base={}, distance_scale={}, angle_base={}, angle_scale={})",
    current.q_accel, current.q_angular_accel, current.r_yaw, current.r_pitch,
    current.r_distance_base, current.r_distance_scale, current.r_angle_base, current.r_angle_scale);
}
}  // namespace

Tracker::Tracker(const std::string & config_path, Solver & solver)
: config_path_(config_path),
  solver_{solver},
  detect_count_(0),
  temp_lost_count_(0),
  state_{"lost"},
  pre_state_{"lost"},
  last_timestamp_(std::chrono::steady_clock::now()),
  omni_target_priority_{ArmorPriority::fifth}
{
  std::error_code ec;
  noise_mtime_ = std::filesystem::last_write_time(config_path_, ec);
  noise_file_missing_ = bool(ec);
  auto yaml = YAML::LoadFile(config_path);
  if (yaml["ekf_noise"]) {
    try {
      apply_noise(yaml, noise_);
    } catch (const std::exception & e) {
      tools::logger()->warn("[Tracker] invalid ekf_noise, using defaults: {}", e.what());
    }
  }
  const auto color = yaml["enemy_color"].as<std::string>();
  if (color != "red" && color != "blue") throw std::invalid_argument("Invalid enemy_color");
  configured_color_ = enemy_color_ = color == "red" ? Color::red : Color::blue;
  if (yaml["max_match_distance_m"]) match_distance_ = yaml["max_match_distance_m"].as<double>();
  if (!std::isfinite(match_distance_) || match_distance_ <= 0)
    throw std::invalid_argument("Invalid max_match_distance_m");
  min_detect_count_ = yaml["min_detect_count"].as<int>();
  max_temp_lost_count_ = yaml["max_temp_lost_count"].as<int>();
  outpost_max_temp_lost_count_ = yaml["outpost_max_temp_lost_count"].as<int>();
  normal_temp_lost_count_ = max_temp_lost_count_;
  if (min_detect_count_ < 1 || max_temp_lost_count_ < 0 || outpost_max_temp_lost_count_ < 0)
    throw std::invalid_argument("Invalid tracker counts");

  // 从配置文件读取相机矩阵并计算图像中心坐标
  auto camera_matrix_data = yaml["camera_matrix"].as<std::vector<double>>();
  if (camera_matrix_data.size() != 9) throw std::invalid_argument("Invalid camera_matrix");
  double cx = camera_matrix_data[2]; // 相机矩阵的第3个元素为图像中心x坐标
  double cy = camera_matrix_data[5]; // 相机矩阵的第6个元素为图像中心y坐标
  img_center_ = cv::Point2f(cx, cy);
}

std::string Tracker::state() const { return state_; }

void Tracker::reset()
{
  state_ = pre_state_ = "lost";
  detect_count_ = temp_lost_count_ = 0;
  target_ = Target{};
}

void Tracker::refresh_noise()
{
  const auto now = std::chrono::steady_clock::now();
  if (now < next_noise_check_) return;
  next_noise_check_ = now + std::chrono::milliseconds(500);
  std::error_code ec;
  const auto stamp = std::filesystem::last_write_time(config_path_, ec);
  if (ec) {
    if (!noise_file_missing_)
      tools::logger()->warn("[Tracker] keeping previous ekf_noise: {}", ec.message());
    noise_file_missing_ = true;
    return;
  }
  if (!noise_file_missing_ && stamp == noise_mtime_) return;
  noise_file_missing_ = false;
  noise_mtime_ = stamp;
  try {
    apply_noise(YAML::LoadFile(config_path_), noise_);
  } catch (const std::exception & e) {
    tools::logger()->warn("[Tracker] keeping previous ekf_noise: {}", e.what());
  }
}

void Tracker::prepare(
  std::list<Armor> & armors, std::chrono::steady_clock::time_point t, int id, bool use_enemy_color)
{
  refresh_noise();
  const auto previous_color = enemy_color_;
  if (use_enemy_color) set_enemy_color(id);
  const auto dt = tools::delta_time(t, last_timestamp_);
  last_timestamp_ = t;
  if (state_ != "lost" && (dt <= 0 || dt > 0.1 || previous_color != enemy_color_)) {
    state_ = pre_state_ = "lost";
    detect_count_ = temp_lost_count_ = 0;
  }
  armors.remove_if([&](const Armor & a) {
    return a.name == ArmorName::not_armor || (use_enemy_color && a.color != enemy_color_) ||
           !std::isfinite(a.center.x) || !std::isfinite(a.center.y);
  });
  armors.sort([this](const Armor & a, const Armor & b) {
    if (a.priority != b.priority) return a.priority < b.priority;
    const auto da = a.center - img_center_;
    const auto db = b.center - img_center_;
    return da.dot(da) < db.dot(db);
  });
}

std::list<Target> Tracker::track(
  std::list<Armor> & armors, std::chrono::steady_clock::time_point t, int id, bool use_enemy_color)
{
  prepare(armors, t, id, use_enemy_color);
  bool found;
  if (state_ == "lost") {
    found = set_target(armors, t);
  }

  else {
    found = update_target(armors, t);
  }

  state_machine(found);

  // 发散检测
  if (state_ != "lost" && target_.diverged()) {
    tools::logger()->debug("[Tracker] Target diverged!");
    state_ = "lost";
    return {};
  }

  // 收敛效果检测：
  if (
    std::accumulate(
      target_.ekf().recent_nis_failures.begin(), target_.ekf().recent_nis_failures.end(), 0) >=
    (0.4 * target_.ekf().window_size)) {
    tools::logger()->debug("[Target] Bad Converge Found!");
    state_ = "lost";
    return {};
  }

  if (state_ == "lost") return {};

  std::list<Target> targets = {target_};
  return targets;
}

std::tuple<omniperception::DetectionResult, std::list<Target>> Tracker::track(
  const std::vector<omniperception::DetectionResult> & detection_queue, std::list<Armor> & armors,
  std::chrono::steady_clock::time_point t,int id, bool use_enemy_color)
{
  omniperception::DetectionResult switch_target{std::list<Armor>(), t, 0, 0};
  prepare(armors, t, id, use_enemy_color);
  omniperception::DetectionResult temp_target{std::list<Armor>(), t, 0, 0};
  if (!detection_queue.empty()) {
    temp_target = detection_queue.front();
  }

  bool found;
  if (state_ == "lost") {
    found = set_target(armors, t);
  }

  // 此时主相机画面中出现了优先级更高的装甲板，切换目标
  else if (state_ == "tracking" && !armors.empty() && armors.front().priority < target_.priority) {
    found = set_target(armors, t);
    tools::logger()->debug("auto_aim switch target to {}", ARMOR_NAMES[armors.front().name]);
  }

  // 此时全向感知相机画面中出现了优先级更高的装甲板，切换目标
  else if (
    state_ == "tracking" && !temp_target.armors.empty() &&
    temp_target.armors.front().priority < target_.priority && target_.convergened()) {
    state_ = "switching";
    switch_target = omniperception::DetectionResult{
      temp_target.armors, t, temp_target.delta_yaw, temp_target.delta_pitch};
    omni_target_priority_ = temp_target.armors.front().priority;
    found = false;
    tools::logger()->debug("omniperception find higher priority target");
  }

  else if (state_ == "switching") {
    found = !armors.empty() && armors.front().priority == omni_target_priority_;
  }

  else if (state_ == "detecting" && pre_state_ == "switching") {
    found = set_target(armors, t);
  }

  else {
    found = update_target(armors, t);
  }

  pre_state_ = state_;
  // 更新状态机
  state_machine(found);

  // 发散检测
  if (state_ != "lost" && target_.diverged()) {
    tools::logger()->debug("[Tracker] Target diverged!");
    state_ = "lost";
    return {switch_target, {}};  // 返回switch_target和空的targets
  }

  if (state_ == "lost") return {switch_target, {}};  // 返回switch_target和空的targets

  std::list<Target> targets = {target_};
  return {switch_target, targets};
}

void Tracker::state_machine(bool found)
{
  if (state_ == "lost") {
    if (!found) return;

    detect_count_ = 1;
    temp_lost_count_ = 0;
    state_ = min_detect_count_ == 1 ? "tracking" : "detecting";
  }

  else if (state_ == "detecting") {
    if (found) {
      detect_count_++;
      if (detect_count_ >= min_detect_count_) state_ = "tracking";
    } else {
      detect_count_ = 0;
      state_ = "lost";
    }
  }

  else if (state_ == "tracking") {
    if (found) return;

    temp_lost_count_ = 1;
    const int limit =
      target_.name == ArmorName::outpost ? outpost_max_temp_lost_count_ : normal_temp_lost_count_;
    state_ = limit == 0 ? "lost" : "temp_lost";
  }

  else if (state_ == "switching") {
    if (found) {
      state_ = "detecting";
    } else {
      temp_lost_count_++;
      if (temp_lost_count_ > 200) state_ = "lost";
    }
  }

  else if (state_ == "temp_lost") {
    if (found) {
      state_ = "tracking";
    } else {
      temp_lost_count_++;
      if (target_.name == ArmorName::outpost)
        //前哨站的temp_lost_count需要设置的大一些
        max_temp_lost_count_ = outpost_max_temp_lost_count_;
      else
        max_temp_lost_count_ = normal_temp_lost_count_;

      if (temp_lost_count_ > max_temp_lost_count_) state_ = "lost";
    }
  }
}

bool Tracker::set_target(std::list<Armor> & armors, std::chrono::steady_clock::time_point t)
{
  if (armors.empty()) return false;

  auto & armor = armors.front();
  if (!solver_.solve(armor)) return false;

  // 根据兵种优化初始化参数
  auto is_balance = (armor.type == ArmorType::big) &&
                    (armor.name == ArmorName::three || armor.name == ArmorName::four ||
                     armor.name == ArmorName::five);

  if (is_balance) {
    Eigen::VectorXd P0_dig{{1, 64, 1, 64, 1, 64, 0.4, 100, 1, 1, 1}};
    target_ = Target(armor, t, 0.2, 2, P0_dig);
  }

  else if (armor.name == ArmorName::outpost) {
    Eigen::VectorXd P0_dig{{1, 64, 1, 64, 1, 81, 0.4, 100, 1e-4, 0, 0}};
    target_ = Target(armor, t, 0.2765, 3, P0_dig);
  }

  else if (armor.name == ArmorName::base) {
    Eigen::VectorXd P0_dig{{1, 64, 1, 64, 1, 64, 0.4, 100, 1e-4, 0, 0}};
    target_ = Target(armor, t, 0.3205, 3, P0_dig);
  }

  else {
    Eigen::VectorXd P0_dig{{1, 64, 1, 64, 1, 64, 0.4, 100, 1, 1, 1}};
    target_ = Target(armor, t, 0.2, 4, P0_dig);
    target_.set_ekf_noise(noise_);
  }

  return true;
}

bool Tracker::update_target(std::list<Armor> & armors, std::chrono::steady_clock::time_point t)
{
  target_.set_ekf_noise(noise_);
  target_.predict(t);

  if (target_.diverged()) return false;
  std::vector<const Armor *> observations;
  observations.reserve(armors.size());
  for (auto & armor : armors) {
    if (armor.name == target_.name && armor.type == target_.armor_type && solver_.solve(armor))
      observations.push_back(&armor);
  }
  // A fixed metric cut on a lone observation discarded legitimate depth changes
  // in replay. Use the distance limit only for ambiguous same-ID detections.
  if (observations.size() == 1) return target_.update(*observations.front());
  return target_.update_frame(observations, match_distance_);
}

bool Tracker::set_enemy_color(int id)
{
  if ((id < 1 || id > 11) && (id < 101 || id > 111)) {
    if (!invalid_id_logged_)
      tools::logger()->warn("[Tracker] Invalid ID {}. Using configured color.", id);
    invalid_id_logged_ = true;
    enemy_color_ = configured_color_;
    return false;
  }
  invalid_id_logged_ = false;
  enemy_color_ = id < 100 ? Color::blue : Color::red;
  return true;
}

Color Tracker::get_enemy_color() const { return enemy_color_; }

}  // namespace auto_aim
