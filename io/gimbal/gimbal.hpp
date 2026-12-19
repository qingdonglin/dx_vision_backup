#ifndef IO__GIMBAL_HPP
#define IO__GIMBAL_HPP

#include <Eigen/Geometry>
#include <atomic>
#include <chrono>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

#include "serial/serial.h"
#include "tools/thread_safe_queue.hpp"

namespace io
{

// 云台到视觉通信数据结构体
struct __attribute__((packed)) GimbalToVision
{
  uint8_t head[2] = {'S', 'P'};
  uint8_t mode;  // 0: 空闲, 1: 自瞄, 2: 小符, 3: 大符
  float yaw;
  float yaw_vel;
  float pitch;
  float pitch_vel;
  float bullet_speed;  // 子弹速度
  int id;
  uint16_t crc16;
};

static_assert(sizeof(GimbalToVision) <= 64);
// 视觉到云台通信数据结构体
struct __attribute__((packed)) VisionToGimbal
{
  uint8_t head[2] = {'S', 'P'};
  uint8_t mode{};  // 0: 不控制, 1: 控制云台但不开火，2: 控制云台且开火
  float yaw{};
  float yaw_vel{};
  float yaw_acc{};
  float pitch{};
  float pitch_vel{};
  float pitch_acc{};
  bool shoot{};
  bool is_empty{};  // 目标是否为空
  uint16_t crc16{};
};

static_assert(sizeof(VisionToGimbal) <= 64);

enum class GimbalMode
{
  IDLE,        // 空闲
  AUTO_AIM,    // 自瞄
  SMALL_BUFF,  // 小符
  BIG_BUFF     // 大符
};

struct GimbalState
{
  float yaw;
  float yaw_vel;
  float pitch;
  float pitch_vel;
  float bullet_speed;
  int id;
  GimbalMode mode = GimbalMode::IDLE;
  std::chrono::steady_clock::time_point received{};
  std::uint64_t generation = 0;  // changes on ID, mode or data gap
};

class Gimbal
{
public:
  Gimbal(const std::string & config_path);

  ~Gimbal();

  GimbalMode mode() const;
  GimbalState state() const;
  std::string str(GimbalMode mode) const;
  std::optional<Eigen::Quaterniond> try_q(std::chrono::steady_clock::time_point t);
  Eigen::Quaterniond q(std::chrono::steady_clock::time_point t);
  
  void send(
    bool control, bool fire, float yaw, float yaw_vel, float yaw_acc, float pitch, float pitch_vel,
    float pitch_acc, bool is_empty = true);

  void send(io::VisionToGimbal VisionToGimbal);

private:
  serial::Serial serial_;

  std::thread thread_;
  std::atomic<bool> quit_ = false;
  mutable std::mutex mutex_;

  GimbalToVision rx_data_;
  std::mutex write_mutex_;
  bool auto_fire_ = false;

  GimbalMode mode_ = GimbalMode::IDLE;
  GimbalState state_{};
  tools::ThreadSafeQueue<
    std::tuple<Eigen::Quaterniond, std::chrono::steady_clock::time_point>, true>
    queue_{1000};
  std::tuple<Eigen::Quaterniond, std::chrono::steady_clock::time_point> data_ahead_;
  std::tuple<Eigen::Quaterniond, std::chrono::steady_clock::time_point> data_behind_;
  bool read(uint8_t * buffer, size_t size);
  void read_thread();
  void reconnect();
};

}  // namespace io

#endif  // IO__GIMBAL_HPP