// Offline only. Never open a camera, serial port or network connection.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <vector>

#include "tasks/auto_aim/multithread/mt_detector.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/auto_aim/yolo.hpp"
#include "tools/logger.hpp"

using Clock = std::chrono::steady_clock;

int main(int argc, char ** argv)
try {
  const bool async = argc == 6 && std::string(argv[5]) == "--async";
  if (argc != 5 && !async) {
    std::cerr << "usage: vision_replay config.yaml video.avi poses.txt frames [--async]\n";
    return 2;
  }
  tools::logger()->set_level(spdlog::level::err);
  cv::VideoCapture video(argv[2]);
  std::ifstream poses(argv[3]);
  const int limit = std::stoi(argv[4]);
  if (!video.isOpened() || !poses || limit <= 0) throw std::runtime_error("bad input");
  std::unique_ptr<auto_aim::YOLO> yolo;
  std::unique_ptr<auto_aim::multithread::MultiThreadDetector> mt;
  if (async) {
    mt = std::make_unique<auto_aim::multithread::MultiThreadDetector>(argv[1], false);
    if (!std::get<0>(mt->debug_pop(1)).empty())
      throw std::runtime_error("Unexpected startup frame");
  } else {
    yolo = std::make_unique<auto_aim::YOLO>(argv[1], false);
  }
  auto_aim::Solver solver(argv[1]);
  auto_aim::Tracker tracker(argv[1], solver);
  int frames = 0, observed = 0, tracked = 0, losses = 0;
  std::vector<double> times;
  cv::Mat frame;
  double last = -1;
  while (frames < limit && video.read(frame)) {
    double t, w, x, y, z;
    if (!(poses >> t >> w >> x >> y >> z) || !std::isfinite(t) || t <= last)
      throw std::runtime_error("missing/invalid timestamp");
    last = t;
    Eigen::Quaterniond q(w, x, y, z);
    if (!q.coeffs().allFinite() || q.norm() < 1e-6) throw std::runtime_error("invalid quaternion");
    solver.set_R_gimbal2world(q.normalized());
    const auto start = Clock::now();
    std::list<auto_aim::Armor> detections;
    if (async) {
      mt->push(frame, start);
      auto [image, result, stamp] = mt->debug_pop(1000);
      if (image.empty() || stamp != start) throw std::runtime_error("Missing asynchronous frame");
      detections = std::move(result);
    } else {
      detections = yolo->detect(frame, frames);
    }
    const auto before = tracker.state();
    auto targets = tracker.track(
      detections,
      Clock::time_point{} +
        std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(t)),
      1);
    if (frames >= 10)
      times.push_back(std::chrono::duration<double, std::milli>(Clock::now() - start).count());
    ++frames;
    observed += !detections.empty();
    tracked += tracker.state() == "tracking";
    losses += before == "tracking" && tracker.state() != "tracking";
    for (const auto & target : targets) {
      if (!target.ekf().x.allFinite() || !target.ekf().P.allFinite())
        throw std::runtime_error("non-finite tracker state");
    }
  }
  if (times.empty()) throw std::runtime_error("need more than ten frames");
  std::sort(times.begin(), times.end());
  std::cout << "frames=" << frames << " blue_frames=" << observed << " tracked=" << tracked
            << " exits=" << losses << " median_ms=" << times[times.size() / 2]
            << " p95_ms=" << times[(times.size() - 1) * 95 / 100] << '\n';
  return 0;
} catch (const std::exception & e) {
  std::cerr << e.what() << '\n';
  return 1;
}
