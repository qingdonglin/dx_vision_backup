#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>

#include "tasks/auto_aim/planner/planner.hpp"
#include "tools/logger.hpp"
#include "tools/trajectory.hpp"

using Clock = std::chrono::steady_clock;
constexpr double pi = 3.14159265358979323846;

void require(bool value, const char * message)
{
  if (!value) throw std::runtime_error(message);
}

auto_aim::Target fixture(double w, double angle, Clock::time_point time, double distance = 3.0)
{
  auto_aim::Armor armor(9, 1.0f, cv::Rect(0, 0, 135, 56), {{0, 0}, {135, 0}, {135, 56}, {0, 56}});
  armor.priority = auto_aim::ArmorPriority::first;
  armor.xyz_in_world = {distance - 0.2 * std::cos(angle), -0.2 * std::sin(angle), 0.1};
  armor.ypr_in_world = {angle, 0, 0};
  auto_aim::Target target(armor, time, 0.2, 4, Eigen::VectorXd::Ones(11));
  // Initialize a deterministic state through the real, non-const test object.
  // Use the production constructor, which initializes the convergence counters.
  auto & state = const_cast<tools::ExtendedKalmanFilter &>(target.ekf()).x;
  state[7] = w;
  state[9] = 0.08;
  state[10] = 0.04;
  return target;
}

Eigen::Vector4d orbit(const Eigen::VectorXd & x, int id, double dt)
{
  const bool alternate = id == 1 || id == 3;
  const double angle = x[6] + id * pi / 2 + x[7] * dt;
  const double radius = x[8] + (alternate ? x[9] : 0);
  return {
    x[0] + x[1] * dt - radius * std::cos(angle), x[2] + x[3] * dt - radius * std::sin(angle),
    x[4] + x[5] * dt + (alternate ? x[10] : 0), std::atan2(std::sin(angle), std::cos(angle))};
}

int nearest(const Eigen::VectorXd & x, double dt)
{
  int selected = 0;
  for (int id = 1; id < 4; ++id) {
    if (orbit(x, id, dt).head<2>().squaredNorm() < orbit(x, selected, dt).head<2>().squaredNorm())
      selected = id;
  }
  return selected;
}

void sample(const char * name, const auto_aim::Plan & p)
{
  require(p.control == p.converged && (!p.fire || p.control), "MPC control guard");
  require(p.control, "MPC did not produce a valid plan");
  std::cout << std::setprecision(17) << "SAMPLE " << name << ' ' << p.fire << ' ' << p.target_yaw
            << ' ' << p.target_pitch << ' ' << p.yaw << ' ' << p.yaw_vel << ' ' << p.yaw_acc << ' '
            << p.pitch << ' ' << p.pitch_vel << ' ' << p.pitch_acc << '\n';
}

int main(int argc, char ** argv)
{
  try {
    require(argc == 2, "Expected the hero.yaml path");
    tools::logger()->set_level(spdlog::level::warn);
    auto_aim::Planner planner(argv[1]);
    const auto frame_time = Clock::time_point{} + std::chrono::seconds(1000);
    const auto now = frame_time + std::chrono::milliseconds(40);
    int checked = 0;
    for (const double w : {-pi, 0.0, pi}) {
      for (const double angle : {-0.8, -0.1, 0.65}) {
        auto target = fixture(w, angle, frame_time);
        sample("rotation", planner.plan(target, 16.5));
        const auto before = target.ekf_x();
        const auto debug_before = planner.debug_xyza;
        const auto preview = planner.preview(target, 16.5, frame_time, now);
        require(preview.valid, "Preview is invalid");
        require((target.ekf_x() - before).norm() == 0, "Preview mutated the frame Target");
        require(
          (planner.debug_xyza - debug_before).norm() == 0, "Preview mutated shared debug state");
        require(std::abs(preview.frame_age_s - 0.04) < 1e-12, "Wrong frame age");
        require(std::abs(preview.delay_s - 0.01) < 1e-12, "Wrong hero delay");
        const auto launch_armor = orbit(before, nearest(before, 0.05), 0.05);
        const tools::Trajectory flight(16.5, launch_armor.head<2>().norm(), launch_armor.z());
        require(!flight.unsolvable, "Fixture has no ballistic solution");
        const double expected_lead = 0.05 + flight.fly_time;
        require(
          std::abs(preview.lead_time_s - expected_lead) < 1e-12, "Wrong prediction timestamp");
        const int id = nearest(before, expected_lead);
        require(
          (preview.xyza - orbit(before, id, expected_lead)).norm() < 1e-10,
          "Preview is not at the predicted impact time");
        require(
          (preview.current_xyza - orbit(before, id, 0)).norm() < 1e-10,
          "Arrow refers to a different physical armor");
        auto delayed = target;
        delayed.predict(now + std::chrono::milliseconds(10));
        const auto delayed_plan = planner.plan(delayed, 16.5);
        require(delayed_plan.control && delayed_plan.converged, "Delayed MPC plan failed");
        require(
          std::abs(delayed_plan.armor_distance - preview.xyza.head<2>().norm()) < 1e-10,
          "Plot must match the selected plate at the reference sample");
        require(
          (planner.debug_xyza - preview.xyza).norm() < 1e-10,
          "MPC debug point was overwritten by the end of the horizon");
        ++checked;
      }
    }
    // The live table is user-calibrated. Check its endpoints independently of the values.
    const auto offsets =
      YAML::LoadFile(argv[1])["distance_offsets"].as<std::vector<std::vector<double>>>();
    auto stationary = fixture(0, 0, frame_time, 1.7);
    const auto initial = planner.plan(stationary, 16.5);
    require(initial.control, "Stationary MPC plan failed");
    const tools::Trajectory flight(16.5, 1.5, 0.1);
    // Interpolate independently at 1.5 m, including the fraction contributed by the near key.
    double yaw = 0, pitch = 0, near_weight = 0;
    for (std::size_t i = 0; i < offsets.size(); ++i) {
      const auto & row = offsets[i];
      const double left = i == 0 ? 1 : (1.5 - offsets[i - 1][0]) / (row[0] - offsets[i - 1][0]);
      const double right = i + 1 == offsets.size() ? 1 :
        (offsets[i + 1][0] - 1.5) / (offsets[i + 1][0] - row[0]);
      const double weight = std::max(0.0, std::min(left, right));
      yaw += weight * row[1];
      pitch += weight * row[2];
      if (i == 0) near_weight = weight;
    }
    require(std::abs(initial.target_yaw - yaw / 57.3) < 1e-6, "Wrong linear yaw interpolation");
    require(
      std::abs(initial.target_pitch + flight.pitch + pitch / 57.3) < 1e-6,
      "Wrong linear pitch interpolation");
    sample("offset_initial", initial);
    planner.adjust_near_yaw(0.5);
    planner.adjust_near_pitch(0.5);
    const auto near = planner.plan(stationary, 16.5);
    yaw += 0.5 * near_weight;
    pitch += 0.5 * near_weight;
    require(std::abs(near.target_yaw - yaw / 57.3) < 1e-6, "Near yaw key changed interpolation");
    require(
      std::abs(near.target_pitch + flight.pitch + pitch / 57.3) < 1e-6,
      "Near pitch key changed interpolation");
    sample("offset_near", near);
    planner.adjust_far_yaw(-0.5);
    planner.adjust_far_pitch(-0.5);
    sample("offset_far", planner.plan(stationary, 16.5));
    planner.reset_offsets();
    sample("offset_reset", planner.plan(stationary, 16.5));
    for (const auto & row : offsets) {
      const auto plan = planner.plan(fixture(0, 0, frame_time, row[0] + 0.2), 16.5);
      const tools::Trajectory flight(16.5, row[0], 0.1);
      require(std::abs(plan.armor_distance - row[0]) < 1e-9, "Wrong plate lookup distance");
      require(std::abs(plan.target_yaw - row[1] / 57.3) < 1e-6, "Wrong table yaw");
      require(
        std::abs(plan.target_pitch + flight.pitch + row[2] / 57.3) < 1e-6, "Wrong table pitch");
    }
    require(planner.plan(std::nullopt, 16.5).armor_distance == 0, "Invalid plan kept a distance");
    std::cout << "PREVIEW_CASES " << checked << '\n';
  } catch (const std::exception & e) {
    std::cerr << "FAIL: " << e.what() << '\n';
    return 1;
  }
}
