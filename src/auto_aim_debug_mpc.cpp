#include <fmt/core.h>

#include <atomic>
#include <chrono>
#include <nlohmann/json.hpp>
#include <opencv2/opencv.hpp>
#include <thread>

#include "io/camera.hpp"
#include "io/gimbal/gimbal.hpp"
#include "tasks/auto_aim/planner/planner.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/auto_aim/yolo.hpp"
#include "tools/exiter.hpp"
#include "tools/img_tools.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/plotter.hpp"
#include "tools/thread_safe_queue.hpp"

using namespace std::chrono_literals;

const std::string keys =
  "{help h usage ? |                        | 输出命令行参数说明}"
  "{@config-path   | configs/standard1.yaml | 位置参数，yaml配置文件路径 }";

int main(int argc, char * argv[])
{
  tools::Exiter exiter;
  tools::Plotter plotter;

  cv::CommandLineParser cli(argc, argv, keys);
  auto config_path = cli.get<std::string>(0);
  if (cli.has("help") || config_path.empty()) {
    cli.printMessage();
    return 0;
  }

  io::Gimbal gimbal(config_path);
  io::Camera camera(config_path);

  auto_aim::YOLO yolo(config_path, true);
  auto_aim::Solver solver(config_path);
  auto_aim::Tracker tracker(config_path, solver);
  auto_aim::Planner planner(config_path);

  tools::ThreadSafeQueue<std::optional<auto_aim::Target>, true> target_queue(1);
  target_queue.push(std::nullopt);

  std::atomic<bool> quit = false;
  auto plan_thread = std::thread([&]() {
    auto t0 = std::chrono::steady_clock::now();

    while (!quit) {
      auto target = target_queue.front();
      auto gs = gimbal.state();
      auto plan = planner.plan(target, gs.bullet_speed);
      auto is_empty = target.has_value() ? false : true;

      gimbal.send(
        plan.control, plan.fire, plan.yaw, plan.yaw_vel, plan.yaw_acc, plan.pitch, plan.pitch_vel,
        plan.pitch_acc, is_empty);

      nlohmann::json data;
      data["t"] = tools::delta_time(std::chrono::steady_clock::now(), t0);

      data["gimbal_yaw"] = gs.yaw * 57.2958;  // 世界坐标系中云台当前yaw角度（单位：度）
      //data["gimbal_yaw_vel"] = gs.yaw_vel;
      data["gimbal_pitch"] = gs.pitch * 57.2958;  // 世界坐标系中云台当前pitch角度（单位：度）
      //data["gimbal_pitch_vel"] = gs.pitch_vel;

      data["target_yaw"] = plan.target_yaw * 57.2958;  //目标在世界坐标系中的yaw角度（单位：度）
      data["target_pitch"] =
        plan.target_pitch * 57.2958;  //目标在世界坐标系中的pitch角度（单位：度）

      data["plan_yaw"] = plan.yaw * 57.2958;  // 期望在世界坐标系中的yaw角度（单位：度）
      // data["plan_yaw_vel"] = plan.yaw_vel;
      // data["plan_yaw_acc"] = plan.yaw_acc;

      data["plan_pitch"] = plan.pitch * 57.2958;  // 期望在世界坐标系中的pitch角度（单位：度）
      // data["plan_pitch_vel"] = plan.pitch_vel;
      // data["plan_pitch_acc"] = plan.pitch_acc;

      data["fire"] = plan.fire ? 1 : 0;
      data["is_empty"] = is_empty ? 1 : 0;
      data["bullet_speed"] = gs.bullet_speed;
      data["robot_id"] = gs.id;
      data["mode"] = plan.control ? (plan.fire ? 2 : 1) : 0;
      if (target.has_value()) {
        data["target_z"] = target->ekf_x()[4];   //z目标在世界坐标系中的z轴位置坐标
        data["target_vz"] = target->ekf_x()[5];  //vz目标在z轴方向的速度分量
      }

      if (target.has_value()) {
        data["w"] = target->ekf_x()[7];
      } else {
        data["w"] = 0.0;
      }

      float diff_yaw = (plan.yaw - gs.yaw)*57.2958;
      float diff_pitch = (plan.pitch - gs.pitch)*57.2958;
      data["diff_yaw"] = diff_yaw;
      data["diff_pitch"] = diff_pitch;
      data["distance"] = target.has_value() ? std::hypot(target->ekf_x()[0], target->ekf_x()[2]) : 0.0;
      
      plotter.plot(data);

      std::this_thread::sleep_for(10ms);
    }
  });

  cv::Mat img;
  std::chrono::steady_clock::time_point t;
  
  // 帧率计算变量
  int frame_count = 0;
  double fps = 0.0;
  std::chrono::steady_clock::time_point last_time = std::chrono::steady_clock::now();

  while (!exiter.exit()) {
    camera.read(img, t);
    auto q = gimbal.q(t);
    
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
    auto targets = tracker.track(armors, t,gimbal.state().id);
    if (!targets.empty())
      target_queue.push(targets.front());
    else
      target_queue.push(std::nullopt);

    if (!targets.empty()) {//绘制目标投影
      auto target = targets.front();

      // 当前帧target更新后
      std::vector<Eigen::Vector4d> armor_xyza_list = target.armor_xyza_list();
      for (const Eigen::Vector4d & xyza : armor_xyza_list) {
        auto image_points =
          solver.reproject_armor(xyza.head(3), xyza[3], target.armor_type, target.name);
        tools::draw_points(img, image_points, {0, 255, 0});
      }

      // Use this camera frame's Target, not a shared point from the plan thread.
      const auto preview = planner.preview(target, gimbal.state().bullet_speed, t);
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
      } else {
        cv::putText(img, "Prediction unavailable", {10, 65},
                    cv::FONT_HERSHEY_SIMPLEX, 0.7, {0, 0, 255}, 2);
      }
    }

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

  quit = true;
  if (plan_thread.joinable()) plan_thread.join();
  gimbal.send(false, false, 0, 0, 0, 0, 0, 0, true);

  return 0;
}
