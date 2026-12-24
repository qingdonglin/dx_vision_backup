#include <unistd.h>
#include <yaml-cpp/yaml.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <vector>

#include "tasks/auto_aim/aimer.hpp"
#include "tools/logger.hpp"

namespace fs = std::filesystem;
int checks = 0;
void require(bool ok, const char * message)
{
  if (!ok) throw std::runtime_error(message);
  ++checks;
}
void near(double actual, double expected, const char * message)
{
  require(std::abs(actual - expected) < 1e-9, message);
}
struct TempConfig
{
  fs::path path =
    fs::temp_directory_path() / ("aimer-offsets-" + std::to_string(getpid()) + ".yaml");
  ~TempConfig()
  {
    std::error_code ec;
    fs::remove(path, ec);
  }
  std::string write(const YAML::Node & yaml)
  {
    std::ofstream out(path);
    out << yaml;
    out.close();
    if (!out) throw std::runtime_error("cannot write temporary config");
    return path.string();
  }
};

auto_aim::Target fixture(double x, double y, double z, double w = 0, double vx = 0)
{
  auto_aim::Armor armor(9, 1.0f, cv::Rect(0, 0, 135, 56), {{0, 0}, {135, 0}, {135, 56}, {0, 56}});
  armor.name = auto_aim::ArmorName::three;
  armor.xyz_in_world = {x, y, z};
  armor.ypr_in_world = {0, 0, 0};
  auto_aim::Target target(
    armor, std::chrono::steady_clock::now(), 0.2, 4, Eigen::VectorXd::Ones(11));
  auto & state = const_cast<tools::ExtendedKalmanFilter &>(target.ekf()).x;
  state[7] = w;
  state[1] = vx;
  return target;
}

int main(int argc, char ** argv)
try {
  require(argc == 2, "expected config path");
  tools::logger()->set_level(spdlog::level::warn);
  const auto original = YAML::LoadFile(argv[1]);
  auto zero = YAML::Clone(original);
  zero.remove("distance_offsets");
  zero.remove("left_yaw_offset");
  zero.remove("right_yaw_offset");
  zero["yaw_offset"] = 0.0;
  zero["pitch_offset"] = 0.0;
  TempConfig temp;
  auto_aim::Aimer baseline(temp.write(zero));
  const auto run = [](auto_aim::Aimer & aimer, const auto_aim::Target & target) {
    return aimer.aim({target}, target.timestamp(), 16.5, false);
  };
  // Use unequal yaw/pitch slopes and three rows to exercise both intervals.
  auto config = YAML::Clone(zero);
  config["yaw_offset"] = 30.0;
  config["pitch_offset"] = 40.0;
  config["distance_offsets"] = YAML::Load("[[0.5, 1, -2], [1.5, 3, 2], [2.5, -1, 4]]");
  auto_aim::Aimer table(temp.write(config));
  const std::vector<std::vector<double>> samples{
    {0.25, 1, -2}, {0.5, 1, -2}, {1, 2, 0}, {1.5, 3, 2}, {2, 1, 3}, {2.5, -1, 4}, {3, -1, 4}};
  for (const auto & row : samples) {
    const auto target = fixture(row[0], 0, 0.12);
    const auto expected = run(baseline, target);
    const auto actual = run(table, target);
    require(expected.control && actual.control, "stationary fixture must be valid");
    near(table.armor_distance(), row[0], "Plot distance must not clamp to a table endpoint");
    near(actual.yaw - expected.yaw, row[1] / 57.3, "yaw interpolation or degree conversion");
    near(actual.pitch - expected.pitch, -row[2] / 57.3, "pitch interpolation or sign");
  }
  // Compensation uses the final predicted plate, including y and excluding z.
  for (const auto & target : {fixture(0.6, 0.8, 0.4), fixture(1.0, 0.0, 0.15, 1.2, 1.0)}) {
    const auto expected = run(baseline, target);
    const auto actual = run(table, target);
    require(expected.control && actual.control, "moving/radial fixture must be valid");
    const double distance = table.debug_aim_point.xyza.head<2>().norm();
    near(table.armor_distance(), distance, "Plot must use the final predicted plate in XY");
    require(
      distance > 0.5 && distance < 1.5, "fixture must remain in first interpolation interval");
    const double ratio = distance - 0.5;
    near(
      actual.yaw - expected.yaw, (1 + 2 * ratio) / 57.3, "predicted plate horizontal distance yaw");
    near(
      actual.pitch - expected.pitch, -(-2 + 4 * ratio) / 57.3,
      "predicted plate horizontal distance pitch");
  }
  auto fixed = YAML::Clone(zero);
  fixed["yaw_offset"] = 2.0;
  fixed["pitch_offset"] = -3.0;
  auto_aim::Aimer legacy(temp.write(fixed));
  const auto target = fixture(1.0, 0.0, 0.1);
  const auto reference = run(baseline, target);
  const auto fallback = run(legacy, target);
  near(fallback.yaw - reference.yaw, 2.0 / 57.3, "fixed yaw fallback");
  near(fallback.pitch - reference.pitch, 3.0 / 57.3, "fixed pitch fallback");
  auto single = YAML::Clone(config);
  single["distance_offsets"] = YAML::Load("[[1.0, -2, 5]]");
  auto_aim::Aimer one_row(temp.write(single));
  for (double distance : {0.5, 2.0}) {
    const auto point = fixture(distance, 0.0, 0.1);
    const auto a = run(one_row, point);
    const auto b = run(baseline, point);
    near(a.yaw - b.yaw, -2.0 / 57.3, "single-row yaw");
    near(a.pitch - b.pitch, -5.0 / 57.3, "single-row pitch");
  }
  auto special = YAML::Clone(config);
  special["left_yaw_offset"] = 7.0;
  special["right_yaw_offset"] = -8.0;
  auto_aim::Aimer modes(temp.write(special));
  const auto l = modes.aim({target}, target.timestamp(), 16.5, io::left_shoot, false);
  const auto r = modes.aim({target}, target.timestamp(), 16.5, io::right_shoot, false);
  near(l.yaw - reference.yaw, 7.0 / 57.3, "left override preserved");
  near(r.yaw - reference.yaw, -8.0 / 57.3, "right override preserved");
  const auto normal = run(table, target);
  near(l.pitch, normal.pitch, "left mode retains distance pitch");
  const auto no_override = table.aim({target}, target.timestamp(), 16.5, io::left_shoot, false);
  near(no_override.yaw, normal.yaw, "unset left override retains distance yaw");
  const auto empty = table.aim({}, target.timestamp(), 16.5, false);
  require(!empty.control && !empty.shoot, "no-target behavior");
  near(table.armor_distance(), 0, "no stale distance after loss");
  near(empty.yaw, 0, "empty yaw");
  near(empty.pitch, 0, "empty pitch");
  for (const char * invalid :
       {"[]", "null", "4", "[[1, 2]]", "[[1, 2, 3], [1, 4, 5]]", "[[2, 2, 3], [1, 4, 5]]",
        "[[-1, 2, 3]]", "[[1, .nan, 3]]", "[[1, 2, .inf]]", "[[.inf, 2, 3]]", "[[1, bad, 3]]"}) {
    auto bad = YAML::Clone(config);
    bad["distance_offsets"] = YAML::Load(invalid);
    bool rejected = false;
    try {
      auto_aim::Aimer invalid_aimer(temp.write(bad));
    } catch (const std::exception &) {
      rejected = true;
    }
    require(rejected, "invalid table must fail explicitly");
  }
  std::cout << "PASS " << checks << " Aimer distance-offset checks\n";
  return 0;
} catch (const std::exception & e) {
  std::cerr << "FAIL " << e.what() << '\n';
  return 1;
}
