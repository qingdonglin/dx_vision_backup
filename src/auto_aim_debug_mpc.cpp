#include <fmt/core.h>

#include <atomic>
#include <chrono>
#include <nlohmann/json.hpp>
#include <opencv2/opencv.hpp>
#include <thread>

#include "io/camera.hpp"
#include "io/gimbal/gimbal.hpp"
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

using namespace std::chrono_literals;

const std::string keys =
  "{help h usage ? |                        | 输出命令行参数说明}"
  "{@config-path   | configs/standard1.yaml | 位置参数，yaml配置文件路径 }";

int main(int argc, char * argv[])
try {
  tools::Exiter exiter;
  tools::Plotter plotter;

  cv::CommandLineParser cli(argc, argv, keys);
  auto config_path = cli.get<std::string>(0);
  if (cli.has("help") || config_path.empty()) {
    cli.printMessage();
    return 0;
  }

  auto_aim::YOLO yolo(config_path, true);
  auto_aim::Solver solver(config_path);
  auto_aim::Tracker tracker(config_path, solver);
  auto_aim::Planner planner(config_path);

  io::Gimbal gimbal(config_path);
  io::Camera camera(config_path);
  auto_aim::MpcSession session(gimbal, planner, &plotter);
  std::uint64_t last_generation = gimbal.state().generation;

  cv::Mat img;
  std::chrono::steady_clock::time_point t;
  
  // 帧率计算变量
  int frame_count = 0;
  double fps = 0.0;
  std::chrono::steady_clock::time_point last_time = std::chrono::steady_clock::now();

  while (!exiter.exit() && !session.failed()) {
    camera.read(img, t);
    const auto pose = img.empty() ? std::nullopt : gimbal.try_q(t);
    if (!pose) {
      session.clear();
      tracker.reset();
      if (cv::waitKey(1) == 'q') break;
      continue;
    }
    const auto gs = gimbal.state();
    if (gs.generation != last_generation) {
      session.clear();
      tracker.reset();
      last_generation = gs.generation;
    }
    const auto & q = *pose;

    // 计算帧率
    frame_count++;
    auto current_time = std::chrono::steady_clock::now();
    double elapsed = std::chrono::duration<double>(current_time - last_time).count();
    if (elapsed > 1.0) { // 每秒更新一次
      fps = frame_count / elapsed;
      frame_count = 0;
      last_time = current_time;
    }

    solver.set_R_gimbal2world(q);
    auto armors = yolo.detect(img);
    const auto targets = tracker.track(armors, t, gs.id);
    session.publish(targets, tracker.state() == "tracking", gs.generation);

    if (!targets.empty()) {
      const auto & target = targets.front();

      // 当前帧target更新后
      std::vector<Eigen::Vector4d> armor_xyza_list = target.armor_xyza_list();
      for (const Eigen::Vector4d & xyza : armor_xyza_list) {
        auto image_points =
          solver.reproject_armor(xyza.head(3), xyza[3], target.armor_type, target.name);
        tools::draw_points(img, image_points, {0, 255, 0});
      }

      // Use this camera frame's Target, not a shared point from the plan thread.
      const auto preview = planner.preview(target, gs.bullet_speed, t);
      if (preview.valid) {
        auto image_points = solver.reproject_armor(
          preview.xyza.head(3), preview.xyza[3], target.armor_type, target.name);
        tools::draw_points(img, image_points, {0, 0, 255});

        // Link the same physical plate at frame time and predicted impact time.
        // Nearest-plate selection may switch plates during rotation.
        const auto current_points = solver.reproject_armor(
          preview.current_xyza.head(3), preview.current_xyza[3], target.armor_type, target.name);
        cv::Point2f from(0, 0), to(0, 0);
        for (std::size_t i = 0; i < image_points.size(); ++i) {
          from += current_points[i];
          to += image_points[i];
        }
        from *= 1.0f / current_points.size();
        to *= 1.0f / image_points.size();
        cv::arrowedLine(img, from, to, {255, 255, 0}, 2, cv::LINE_AA, 0, 0.2);

        cv::putText(
          img, fmt::format("Prediction: +{:.0f}ms | w: {:.2f}rad/s",
                           preview.lead_time_s * 1000, preview.angular_velocity),
          {10, 65}, cv::FONT_HERSHEY_SIMPLEX, 0.7, {0, 0, 255}, 2);
        cv::putText(
          img, fmt::format("age {:.0f} + delay {:.0f} + flight {:.0f} ms",
                           preview.frame_age_s * 1000, preview.delay_s * 1000,
                           preview.fly_time_s * 1000),
          {10, 95}, cv::FONT_HERSHEY_SIMPLEX, 0.65, {0, 255, 255}, 2);
        if (preview.assumed_speed)
          cv::putText(
            img, fmt::format("DEBUG assumed speed {:.1f} m/s", preview.speed_mps), {10, 155},
            cv::FONT_HERSHEY_SIMPLEX, 0.65, {0, 165, 255}, 2);
      } else {
        cv::putText(img, "Prediction unavailable", {10, 65},
                    cv::FONT_HERSHEY_SIMPLEX, 0.7, {0, 0, 255}, 2);
      }
    }

    cv::putText(
      img,
      fmt::format(
        "{} | {} | auto_fire {} | {:.1f} m/s", tracker.state(), gimbal.str(gs.mode),
        planner.auto_fire() ? "ON" : "OFF", gs.bullet_speed),
      {10, 125}, cv::FONT_HERSHEY_SIMPLEX, 0.65, {0, 255, 255}, 2);
    // 显示帧率
    std::string fps_text = fmt::format("FPS: {:.1f}", fps);
    cv::putText(img, fps_text, cv::Point(10, 30), cv::FONT_HERSHEY_SIMPLEX, 1.0, cv::Scalar(0, 255, 0), 2);
    
    cv::resize(img, img, {}, 0.5, 0.5);  // 显示时缩小图片尺寸
    cv::imshow("reprojection", img);
    auto key = cv::waitKey(1);
    if (key == 'q') break;
    // ===== 按键动态调 distance_offsets 表 =====
    // 近点(表第一行, 0.5m): w/s 调 pitch, a/d 调 yaw
    if (key == 'w') planner.adjust_near_pitch(0.5);
    if (key == 's') planner.adjust_near_pitch(-0.5);
    if (key == 'a') planner.adjust_near_yaw(0.5);
    if (key == 'd') planner.adjust_near_yaw(-0.5);
    // 远点(表最后一行, 2.5m): i/k 调 pitch, j/l 调 yaw
    if (key == 'i') planner.adjust_far_pitch(0.5);
    if (key == 'k') planner.adjust_far_pitch(-0.5);
    if (key == 'j') planner.adjust_far_yaw(0.5);
    if (key == 'l') planner.adjust_far_yaw(-0.5);
    if (key == 'r') planner.reset_offsets();
  }
  return session.failed() ? 1 : 0;
} catch (const std::exception & e) {
  tools::logger()->error("MPC stopped: {}", e.what());
  return 1;
}
