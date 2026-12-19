#include <atomic>
#include <chrono>
#include <opencv2/opencv.hpp>
#include <thread>

#include "io/camera.hpp"
#include "mpc_session.hpp"
#include "tasks/auto_aim/planner/planner.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/auto_aim/yolo.hpp"
#include "tools/exiter.hpp"
#include "tools/img_tools.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/plotter.hpp"
#include "tools/recorder.hpp"

const std::string keys =
  "{help h usage ? | | 输出命令行参数说明}"
  "{@config-path   | | yaml配置文件路径 }";

using namespace std::chrono_literals;

int main(int argc, char * argv[])
try {
  cv::CommandLineParser cli(argc, argv, keys);
  auto config_path = cli.get<std::string>("@config-path");
  if (cli.has("help") || !cli.has("@config-path")) {
    cli.printMessage();
    return 0;
  }

  tools::Exiter exiter;
  tools::Recorder recorder;

  auto_aim::YOLO yolo(config_path, false);
  auto_aim::Solver solver(config_path);
  auto_aim::Tracker tracker(config_path, solver);
  auto_aim::Planner planner(config_path);

  io::Gimbal gimbal(config_path);
  io::Camera camera(config_path);
  auto_aim::MpcSession session(gimbal, planner);
  std::uint64_t last_generation = gimbal.state().generation;

  cv::Mat img;
  std::chrono::steady_clock::time_point t;

  while (!exiter.exit() && !session.failed()) {
    camera.read(img, t);
    const auto pose = img.empty() ? std::nullopt : gimbal.try_q(t);
    if (!pose) {
      session.clear();
      tracker.reset();
      continue;
    }
    const auto gs = gimbal.state();
    if (gs.generation != last_generation) {
      session.clear();
      tracker.reset();
      last_generation = gs.generation;
    }
    const auto & q = *pose;

    recorder.record(img, q, t);
    solver.set_R_gimbal2world(q);

    if (gs.mode != io::GimbalMode::AUTO_AIM) {
      session.clear();
      continue;
    }
    auto armors = yolo.detect(img);
    const auto targets = tracker.track(armors, t, gs.id);
    session.publish(targets, tracker.state() == "tracking", gs.generation);
  }
  return session.failed() ? 1 : 0;
} catch (const std::exception & e) {
  tools::logger()->error("MPC stopped: {}", e.what());
  return 1;
}
