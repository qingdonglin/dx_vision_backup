#include "commandgener.hpp"

#include "tasks/auto_aim/armor_distance_plot.hpp"
#include "tools/math_tools.hpp"

namespace auto_aim
{
namespace multithread
{

CommandGener::CommandGener(
  auto_aim::Shooter & shooter, auto_aim::Aimer & aimer, io::Gimbal & gimbal,
  tools::Plotter & plotter, bool debug)
: shooter_(shooter), aimer_(aimer), gimbal_(gimbal), plotter_(plotter), stop_(false), debug_(debug)
{
  thread_ = std::thread(&CommandGener::generate_command, this);
}

CommandGener::~CommandGener()
{
  {
    std::lock_guard<std::mutex> lock(mtx_);
    stop_ = true;
  }
  cv_.notify_all();
  if (thread_.joinable()) thread_.join();
  gimbal_.send(false, false, 0, 0, 0, 0, 0, 0);
}

void CommandGener::push(
  const std::list<auto_aim::Target> & targets, const std::chrono::steady_clock::time_point & t,
  double bullet_speed, const Eigen::Vector3d & gimbal_pos)
{
  std::lock_guard<std::mutex> lock(mtx_);
  latest_ = {targets, t, bullet_speed, gimbal_pos};
  cv_.notify_one();
}

void CommandGener::generate_command()
{
  auto t0 = std::chrono::steady_clock::now();
  // Idle diagnostics must never change the active Aimer's plate selection.
  std::optional<Aimer> preview;
  if (debug_) preview.emplace(aimer_);
  auto next_preview = t0;
  bool was_active = false;
  while (!stop_) {
    std::optional<Input> input;
    {
      std::lock_guard<std::mutex> lock(mtx_);
      if (latest_ && tools::delta_time(std::chrono::steady_clock::now(), latest_->t) < 0.2) {
        input = latest_;
      } else
        input = std::nullopt;
    }
    if (input && gimbal_.mode() == io::GimbalMode::AUTO_AIM) {
      was_active = true;
      //can通信的命令生成
      // auto command = aimer_.aim(input->targets_, input->t, input->bullet_speed);
      // command.shoot = shooter_.shoot(command, aimer_, input->targets_, input->gimbal_pos);
      // command.horizon_distance = input->targets_.empty()
      //                              ? 0
      //                              : std::sqrt(
      //                                  tools::square(input->targets_.front().ekf_x()[0]) +
      //                                  tools::square(input->targets_.front().ekf_x()[2]));

      //串口gimbal命令生成
      io::VisionToGimbal VisionToGimbal{};
      auto command = aimer_.aim(input->targets_, input->t, input->bullet_speed);
      bool fire = shooter_.shoot(command, aimer_, input->targets_, input->gimbal_pos);
      VisionToGimbal.mode = input->targets_.empty() || !command.control ? 0 : (fire ? 2 : 1);
      VisionToGimbal.yaw = command.yaw;
      VisionToGimbal.pitch = command.pitch;
      VisionToGimbal.shoot = fire;
      VisionToGimbal.is_empty = input->targets_.empty();

      

      gimbal_.send(VisionToGimbal);  // 串口通信至云台

      //debug VisionToGimbal Data
      // if (debug_) {
      //   int mode = static_cast<int>(VisionToGimbal.mode);
      //   float yaw = VisionToGimbal.yaw;
      //   float pitch = VisionToGimbal.pitch;
      //   bool shoot = VisionToGimbal.shoot;
      //   tools::logger()->debug(
      //     "[CommandGener] Data sent to gimbal. Mode: {}, Yaw: {:.2f}, Pitch: {:.2f}, "
      //     "Shoot: {}",
      //     mode, yaw * 57.3, pitch * 57.3, shoot);
      // }

      if (debug_) {
        nlohmann::json data;
        data["t"] = tools::delta_time(std::chrono::steady_clock::now(), t0);
        int mode = static_cast<int>(VisionToGimbal.mode);
        float yaw = VisionToGimbal.yaw;
        float pitch = VisionToGimbal.pitch;
        bool shoot = VisionToGimbal.shoot;
        data["cmd_mode"] = mode;
        data["cmd_yaw"] = yaw * 57.3;
        data["cmd_pitch"] = pitch * 57.3;
        data["shoot"] = shoot;
        data["is_empty"] = VisionToGimbal.is_empty;
        add_armor_distance(data, aimer_.armor_distance());
        plotter_.plot(data);
      }
    }
    if ((!input || gimbal_.mode() != io::GimbalMode::AUTO_AIM) && was_active) {
      gimbal_.send(false, false, 0, 0, 0, 0, 0, 0);
      was_active = false;
      next_preview = t0;
    }
    if (preview && !was_active && std::chrono::steady_clock::now() >= next_preview) {
      // Keep Plot visible in idle mode at 20 Hz. No command is sent from this path.
      const auto now = std::chrono::steady_clock::now();
      next_preview = now + std::chrono::milliseconds(50);
      double distance = 0.0;
      if (input && !input->targets_.empty()) {
        preview->aim(input->targets_, input->t, input->bullet_speed);
        distance = preview->armor_distance();
      }
      nlohmann::json data{{"t", tools::delta_time(now, t0)}};
      add_armor_distance(data, distance);
      plotter_.plot(data);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));  //approximately 200Hz
  }
}

}  // namespace multithread

}  // namespace auto_aim
