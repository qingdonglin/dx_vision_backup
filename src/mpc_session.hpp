#pragma once

#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <thread>

#include "io/gimbal/gimbal.hpp"
#include "tasks/auto_aim/armor_distance_plot.hpp"
#include "tasks/auto_aim/planner/planner.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/plotter.hpp"

namespace auto_aim
{
// One immutable frame for both eligibility checks and diagnostics.
struct MpcFrame
{
  std::optional<Target> target;
  bool confirmed = false;
  std::uint64_t generation = 0;

  bool usable(const io::GimbalState & state, std::chrono::steady_clock::time_point now) const
  {
    using namespace std::chrono_literals;
    return target && confirmed && generation == state.generation &&
           state.mode == io::GimbalMode::AUTO_AIM && now >= state.received &&
           now - state.received < 100ms && now >= target->timestamp() &&
           now - target->timestamp() < 100ms;
  }
};

// The worker is the only serial writer. Destruction joins it before sending a final stop.
class MpcSession
{
public:
  MpcSession(io::Gimbal & gimbal, Planner & planner, tools::Plotter * plotter = nullptr)
  : gimbal_(gimbal), planner_(planner), plotter_(plotter), worker_(&MpcSession::run, this)
  {
  }

  ~MpcSession()
  {
    stop_ = true;
    if (worker_.joinable()) worker_.join();
    send({});
  }

  bool failed() const { return failed_; }

  void publish(const std::list<Target> & targets, bool confirmed, std::uint64_t generation)
  {
    auto next = std::make_shared<MpcFrame>();
    if (!targets.empty()) next->target = targets.front();
    next->confirmed = confirmed;
    next->generation = generation;
    std::atomic_store(&latest_, std::move(next));
  }

  void clear() { publish({}, false, 0); }

private:
  using Clock = std::chrono::steady_clock;
  io::Gimbal & gimbal_;
  Planner & planner_;
  tools::Plotter * plotter_;
  std::atomic<bool> stop_{false}, failed_{false};
  std::shared_ptr<MpcFrame> latest_ = std::make_shared<MpcFrame>();
  const Clock::time_point start_ = Clock::now();
  std::thread worker_;

  void send(const Plan & plan)
  {
    gimbal_.send(
      plan.control, plan.fire, plan.yaw, plan.yaw_vel, plan.yaw_acc, plan.pitch, plan.pitch_vel,
      plan.pitch_acc, !plan.control);
  }

  void run()
  try {
    using namespace std::chrono_literals;
    while (!stop_) {
      const auto frame = std::atomic_load(&latest_);
      const auto state = gimbal_.state();
      Plan plan{};
      const auto started = Clock::now();
      const bool debug = plotter_ && frame->target && started >= frame->target->timestamp() &&
                         started - frame->target->timestamp() < 100ms;
      // Keep tracking with the original fallback when muzzle speed is absent.
      const double planning_speed = Planner::debug_speed(state.bullet_speed);
      if (debug || frame->usable(state, started))
        plan = planner_.plan(frame->target, planning_speed);

      // A mode switch, timeout or lost observation during solve invalidates its result.
      const auto current = gimbal_.state();
      const auto now = Clock::now();
      const bool valid =
        !stop_ && frame == std::atomic_load(&latest_) && frame->usable(current, now);
      Plan output = valid && plan.converged ? plan : Plan{};
      send(output);
      if (plotter_) plot(*frame, current, plan, output, now, valid, planning_speed);
      std::this_thread::sleep_for(10ms);
    }
  } catch (const std::exception & e) {
    failed_ = true;
    send({});
    tools::logger()->error("MPC worker stopped: {}", e.what());
  }

  void plot(
    const MpcFrame & frame, const io::GimbalState & gs, const Plan & plan, const Plan & output,
    Clock::time_point now, bool valid, double planning_speed)
  {
    constexpr double deg = 180.0 / CV_PI;
    const auto * x = frame.target ? &frame.target->ekf().x : nullptr;
    nlohmann::json data{
      {"t", tools::delta_time(now, start_)},
      {"gimbal_yaw", gs.yaw * deg},
      {"gimbal_pitch", gs.pitch * deg},
      {"target_yaw", plan.target_yaw * deg},
      {"target_pitch", plan.target_pitch * deg},
      {"plan_yaw", plan.yaw * deg},
      {"plan_pitch", plan.pitch * deg},
      {"fire", int(output.fire)},
      {"is_empty", int(!output.control)},
      {"bullet_speed", gs.bullet_speed},
      {"planning_speed", planning_speed},
      {"debug_assumed_speed", int(planning_speed != gs.bullet_speed)},
      {"gimbal_mode", static_cast<int>(gs.mode)},
      {"output_yaw", output.yaw * deg},
      {"output_pitch", output.pitch * deg},
      {"output_control", int(output.control)},
      {"robot_id", gs.id},
      {"mode", output.control ? (output.fire ? 2 : 1) : 0},
      {"target_z", x ? (*x)[4] : 0.0},
      {"target_vz", x ? (*x)[5] : 0.0},
      {"w", x ? (*x)[7] : 0.0},
      {"r1", x ? (*x)[8] : 0.0},
      {"r2", x ? (*x)[8] + (*x)[9] : 0.0},
      {"nis", x ? frame.target->ekf().last_nis : 0.0},
      {"frame_age_ms", x ? 1000 * tools::delta_time(now, frame.target->timestamp()) : -1.0},
      {"pose_age_ms", 1000 * tools::delta_time(now, gs.received)},
      {"tracking", int(frame.confirmed)},
      {"input_valid", int(valid)},
      {"mpc_converged", int(plan.converged)},
      {"auto_fire", int(planner_.auto_fire())},
      {"diff_yaw", tools::limit_rad(plan.yaw - gs.yaw) * deg},
      {"diff_pitch", (plan.pitch - gs.pitch) * deg},
      {"distance", x ? std::hypot((*x)[0], (*x)[2]) : 0.0}};
    // Permit a fresh diagnostic measurement even when the gimbal is idle.
    const bool tracked = frame.confirmed && frame.target && frame.generation == gs.generation &&
                         now >= frame.target->timestamp() &&
                         now - frame.target->timestamp() < std::chrono::milliseconds(100);
    add_armor_distance(data, tracked ? plan.armor_distance : 0.0);
    plotter_->plot(data);
  }
};
}  // namespace auto_aim
