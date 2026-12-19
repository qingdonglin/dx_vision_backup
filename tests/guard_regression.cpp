#include <unistd.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <stdexcept>

#include "src/mpc_session.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tools/thread_safe_queue.hpp"
#include "tools/trajectory.hpp"

using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;
using namespace auto_aim;
namespace fs = std::filesystem;

int checks = 0;
#define CHECK(expr)                               \
  do {                                            \
    if (!(expr)) throw std::runtime_error(#expr); \
    ++checks;                                     \
  } while (false)

Armor sample()
{
  Armor a(0, 3, 1.0f, cv::Rect(0, 0, 135, 56), {{0, 0}, {135, 0}, {135, 56}, {0, 56}});
  a.xyz_in_world = {2.8, 0, 0.1};
  a.ypd_in_world = tools::xyz2ypd(a.xyz_in_world);
  a.ypr_in_world = {0, 0, 0};
  return a;
}

void filter_checks()
{
  const auto inf = std::numeric_limits<double>::infinity();
  CHECK(!std::isfinite(tools::limit_rad(inf)));
  CHECK(tools::limit_rad(-CV_PI) == CV_PI);
  CHECK(tools::Trajectory(0, 1, 1).unsolvable);
  CHECK(tools::Trajectory(10, 0, 1).unsolvable);
  for (int n : {1, 2, 3, 4}) {
    const Eigen::MatrixXd I = Eigen::MatrixXd::Identity(n, n);
    tools::ExtendedKalmanFilter f(Eigen::VectorXd::Zero(n), I);
    Eigen::VectorXd z = Eigen::VectorXd::Zero(n);
    z[0] = 2;
    f.update(z, I, I);
    CHECK(f.last_update_ok);
    CHECK(std::abs(f.last_nis - 2.0) < 1e-10);
    CHECK(std::abs(f.x[0] - 1.0) < 1e-10);
    CHECK(f.P.isApprox(0.5 * I));
    CHECK(f.data.at("nis_fail") == 0);
    z[0] = 10;
    f.update(z, I, I);
    CHECK(f.data.at("nis_fail") == 1);
    f.update(f.x, I, I);
    CHECK(f.data.at("nis_fail") == 0);
    const auto x = f.x;
    const auto P = f.P;
    f.update(z, 0 * I, 0 * I);
    CHECK(!f.last_update_ok && x == f.x && P == f.P);
    z[0] = inf;
    f.update(z, I, I);
    CHECK(!f.last_update_ok && x == f.x && P == f.P);
  }
  tools::ThreadSafeQueue<int, true> latest(1);
  latest.push(1);
  latest.push(2);
  CHECK(latest.pop() == 2);
  int out = 0;
  CHECK(!latest.try_pop(out, 1));
}

void target_checks()
{
  const auto t = Clock::now();
  auto a = sample();
  CHECK(a.priority == ArmorPriority::fifth && !a.duplicated);
  CHECK(a.name == ArmorName::three && a.type == ArmorType::small);
  Armor roi(0, 3, 1.0f, a.box, a.points, {10, 20});
  CHECK(roi.priority == a.priority && roi.center == a.center + cv::Point2f(10, 20));
  for (int count : {2, 3, 4}) {
    Target target(a, t, 0.2, count, Eigen::VectorXd::Ones(11));
    CHECK(target.update(a));
    CHECK(target.last_id == 0 && !target.diverged());
    CHECK(target.armor_xyza_list().size() == static_cast<std::size_t>(count));
    auto far = a;
    far.xyz_in_world[0] += 3;
    far.ypd_in_world = tools::xyz2ypd(far.xyz_in_world);
    CHECK(!target.update_frame({&far}, 0.6));
    auto reference = target;
    CHECK(reference.update(a));
    CHECK(target.update_frame({&a, &a, &far}, 0.6));
    CHECK(reference.ekf().P.isApprox(target.ekf().P));
    auto bad = a;
    bad.ypd_in_world[1] = std::numeric_limits<double>::quiet_NaN();
    CHECK(!target.update(bad));
    CHECK(reference.ekf().P.isApprox(target.ekf().P));
  }
  Target empty;
  CHECK(empty.diverged() && !empty.update(a));
}

struct TemporaryConfig
{
  fs::path path = fs::temp_directory_path() / ("dx_guard_" + std::to_string(getpid()) + ".yaml");
  ~TemporaryConfig()
  {
    std::error_code ec;
    fs::remove(path, ec);
  }
  std::string save(const YAML::Node & node)
  {
    std::ofstream file(path);
    file << node;
    file.close();
    if (!file) throw std::runtime_error("test config write failed");
    return path.string();
  }
};

void config_checks(const std::string & file)
{
  TemporaryConfig temp;
  auto config = YAML::LoadFile(file);
  config["auto_fire"] = false;
  Planner planner(temp.save(config));
  CHECK(!planner.auto_fire());
  const Target target(3, 0, 0.2, 0.1);
  const auto plan = planner.plan(target, 16.5);
  CHECK(plan.control && !plan.fire);
  CHECK(!planner.plan(std::nullopt, 16.5).control);
  CHECK(!planner.plan(target, 0).control);
  CHECK(Planner::debug_speed(0) == 22);
  CHECK(Planner::debug_speed(16.5) == 16.5);
  const auto preview = planner.preview(target, 0, target.timestamp(), target.timestamp());
  CHECK(preview.valid && preview.assumed_speed && preview.speed_mps == 22);
  CHECK(!planner.preview(target, 16.5, target.timestamp(), target.timestamp()).assumed_speed);

  CHECK(!planner.plan(target, std::numeric_limits<double>::quiet_NaN()).control);
  CHECK(!planner.plan(target, 26).control);
  Target stale(sample(), Clock::now() - 5s, 0.2, 4, Eigen::VectorXd::Ones(11));
  CHECK(!planner.plan(std::optional<Target>{stale}, 16.5).control);
  Target future(sample(), Clock::now() + 5s, 0.2, 4, Eigen::VectorXd::Ones(11));
  CHECK(!planner.plan(std::optional<Target>{future}, 16.5).control);
  config.remove("auto_fire");
  Planner no_switch(temp.save(config));
  CHECK(!no_switch.auto_fire() && !no_switch.plan(target, 16.5).fire);
  auto invalid = [&](const std::string & key, const std::string & value) {
    auto copy = YAML::Clone(config);
    copy[key] = YAML::Load(value);
    try {
      Planner p(temp.save(copy));
    } catch (const std::exception &) {
      return true;
    }
    return false;
  };
  CHECK(invalid("Q_yaw", "[1]"));
  CHECK(invalid("R_pitch", "[-1]"));
  CHECK(invalid("distance_offsets", "[[1,0,0],[1,0,0]]"));
  CHECK(invalid("distance_offsets", "[[1,0,0],[0.5,0,0]]"));
  CHECK(invalid("low_speed_delay_time", ".nan"));
  CHECK(invalid("max_yaw_acc", "-1"));
  config["camera_matrix"] = YAML::Load("[1,2]");
  bool rejected = false;
  try {
    Solver broken(temp.save(config));
  } catch (const std::exception &) {
    rejected = true;
  }
  CHECK(rejected);
}

void session_checks()
{
  const auto now = Clock::now();
  io::GimbalState gs{};
  gs.received = now;
  gs.bullet_speed = 16.5;
  gs.mode = io::GimbalMode::AUTO_AIM;
  MpcFrame frame{Target(sample(), now, 0.2, 4, Eigen::VectorXd::Ones(11)), true, 0};
  CHECK(frame.usable(gs, now));
  gs.bullet_speed = 0;
  CHECK(frame.usable(gs, now));
  gs.bullet_speed = 16.5;
  CHECK(frame.usable(gs, now + 99ms));
  CHECK(!frame.usable(gs, now + 100ms));
  CHECK(!frame.usable(gs, now - 1ms));
  gs.received = now - 100ms;
  CHECK(!frame.usable(gs, now));
  gs.received = now;
  gs.mode = io::GimbalMode::IDLE;
  CHECK(!frame.usable(gs, now));
  gs.mode = io::GimbalMode::AUTO_AIM;
  frame.confirmed = false;
  CHECK(!frame.usable(gs, now));
  frame.confirmed = true;
  ++gs.generation;
  CHECK(!frame.usable(gs, now));
  CHECK(!MpcFrame{}.usable(gs, now));
}

void tracker_checks(const std::string & file)
{
  TemporaryConfig temp;
  auto config = YAML::LoadFile(file);
  config["min_detect_count"] = 5;
  Solver solver(temp.save(config));
  Tracker tracker(temp.path.string(), solver);
  auto a = sample();
  a.points = solver.reproject_armor(a.xyz_in_world, 0.2, a.type, a.name);
  auto invalid = a;
  invalid.points.clear();
  CHECK(!solver.solve(invalid));
  invalid.points.assign(4, {0, 0});
  CHECK(!solver.solve(invalid));
  const auto t = Clock::now();
  auto frame = [&](int index, bool present) {
    std::list<Armor> armors;
    if (present) armors.push_back(a);
    return tracker.track(armors, t + index * 20ms, 1);
  };
  for (int i = 0; i < 4; ++i) {
    CHECK(!frame(i, true).empty());
    CHECK(tracker.state() == "detecting");
  }
  CHECK(!frame(4, true).empty() && tracker.state() == "tracking");
  CHECK(!frame(5, false).empty() && tracker.state() == "temp_lost");
  CHECK(!frame(6, true).empty() && tracker.state() == "tracking");
  CHECK(!frame(6, true).empty() && tracker.state() == "detecting");
  tracker.reset();
  CHECK(tracker.state() == "lost" && frame(7, false).empty());
  config["ekf_noise"]["q_accel"] = 8.0;
  temp.save(config);
  std::this_thread::sleep_for(530ms);
  const auto single = [&](int i) {
    auto targets = frame(i, true);
    if (targets.empty()) throw std::runtime_error("missing synthetic frame");
    return targets.front();
  };
  auto prior = single(8);
  auto predicted_variance = [](Target target) {
    const double before = target.ekf().P(1, 1);
    target.predict(0.1);
    return target.ekf().P(1, 1) - before;
  };
  CHECK(std::abs(predicted_variance(prior) - 0.08) < 1e-8);
  config["ekf_noise"]["q_accel"] = -1.0;
  temp.save(config);
  std::this_thread::sleep_for(530ms);
  CHECK(std::abs(predicted_variance(single(9)) - 0.08) < 1e-8);
  config["ekf_noise"]["q_accel"] = 12.0;
  temp.save(config);
  std::this_thread::sleep_for(530ms);
  CHECK(std::abs(predicted_variance(single(10)) - 0.12) < 1e-8);
  CHECK(std::abs(predicted_variance(prior) - 0.08) < 1e-8);
}

int main(int argc, char ** argv)
try {
  if (argc != 2) return 2;
  filter_checks();
  target_checks();
  config_checks(argv[1]);
  session_checks();
  tracker_checks(argv[1]);
  std::cout << "checks=" << checks << '\n';
} catch (const std::exception & e) {
  std::cerr << "Failed check " << checks + 1 << ": " << e.what() << '\n';
  return 1;
}
