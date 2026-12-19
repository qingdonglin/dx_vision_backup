#include "gimbal.hpp"

#include <cmath>
#include <stdexcept>

#include "tools/crc.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/yaml.hpp"

namespace io
{
Gimbal::Gimbal(const std::string & config_path)
{
  auto yaml = tools::load(config_path);
  if (yaml["auto_fire"]) auto_fire_ = yaml["auto_fire"].as<bool>();
  auto com_port = tools::read<std::string>(yaml, "com_port");
  auto baud_rate = tools::read<int>(yaml, "baud_rate");
  try {
    serial_.setPort(com_port);
    serial_.setBaudrate(baud_rate); 
    serial::Timeout timeout = serial::Timeout::simpleTimeout(100);
    serial_.setTimeout(timeout);
    serial_.open();
  } catch (const std::exception & e) {
    tools::logger()->error("[Gimbal] Failed to open serial: {}", e.what());
    throw;
  }

  thread_ = std::thread(&Gimbal::read_thread, this);

  if (!queue_.try_pop(data_ahead_, 2000) || !queue_.try_pop(data_behind_, 2000)) {
    quit_ = true;
    thread_.join();
    serial_.close();
    throw std::runtime_error("No valid initial gimbal pose");
  }
  tools::logger()->info("[Gimbal] Initialized successfully.");
}

Gimbal::~Gimbal()
{
  quit_ = true;
  if (thread_.joinable()) thread_.join();
  serial_.close();
}

GimbalMode Gimbal::mode() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return mode_;
}

GimbalState Gimbal::state() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return state_;
}

std::string Gimbal::str(GimbalMode mode) const
{
  switch (mode) {
    case GimbalMode::IDLE:
      return "IDLE";
    case GimbalMode::AUTO_AIM:
      return "AUTO_AIM";
    case GimbalMode::SMALL_BUFF:
      return "SMALL_BUFF";
    case GimbalMode::BIG_BUFF:
      return "BIG_BUFF";
    default:
      return "INVALID";
  }
}

std::optional<Eigen::Quaterniond> Gimbal::try_q(std::chrono::steady_clock::time_point t)
{
  using namespace std::chrono;
  // A single camera consumer owns this bracket. Reuse it for adjacent frames.
  const auto deadline = steady_clock::now() + milliseconds(50);
  while (std::get<1>(data_behind_) < t) {
    auto remaining = duration_cast<milliseconds>(deadline - steady_clock::now()).count();
    decltype(data_behind_) next;
    if (remaining <= 0 || !queue_.try_pop(next, static_cast<int>(remaining))) return std::nullopt;
    if (std::get<1>(next) <= std::get<1>(data_behind_)) continue;
    data_ahead_ = data_behind_;
    data_behind_ = next;
  }
  const auto & [qa, ta] = data_ahead_;
  const auto & [qb, tb] = data_behind_;
  if (t < ta || tb <= ta || tb - ta > milliseconds(100)) return std::nullopt;
  const double fraction = duration<double>(t - ta).count() / duration<double>(tb - ta).count();
  return qa.slerp(fraction, qb).normalized();
}

Eigen::Quaterniond Gimbal::q(std::chrono::steady_clock::time_point t)
{
  auto pose = try_q(t);
  if (!pose) throw std::runtime_error("Gimbal pose unavailable for this frame");
  return *pose;
}

void Gimbal::send(io::VisionToGimbal packet)
{
  std::lock_guard<std::mutex> lock(write_mutex_);
  if (
    !std::isfinite(packet.yaw) || !std::isfinite(packet.yaw_vel) ||
    !std::isfinite(packet.yaw_acc) || !std::isfinite(packet.pitch) ||
    !std::isfinite(packet.pitch_vel) || !std::isfinite(packet.pitch_acc)) {
    packet = VisionToGimbal{};
    packet.is_empty = true;
  }
  // Keep the two on-wire indications consistent, also for legacy senders.
  packet.shoot = auto_fire_ && packet.shoot && packet.mode == 2 && !packet.is_empty;
  if (packet.mode == 2 && !packet.shoot) packet.mode = 1;
  packet.crc16 =
    tools::get_crc16(reinterpret_cast<uint8_t *>(&packet), sizeof(packet) - sizeof(packet.crc16));
  try {
    if (serial_.write(reinterpret_cast<uint8_t *>(&packet), sizeof(packet)) != sizeof(packet))
      tools::logger()->warn("[Gimbal] Short serial write");
  } catch (const std::exception & e) {
    tools::logger()->warn("[Gimbal] Failed to write serial: {}", e.what());
  }
}

void Gimbal::send(
  bool control, bool fire, float yaw, float yaw_vel, float yaw_acc, float pitch, float pitch_vel,
  float pitch_acc, bool is_empty)
{
  VisionToGimbal packet{};
  packet.mode = control ? (fire ? 2 : 1) : 0;
  packet.yaw = yaw;
  packet.yaw_vel = yaw_vel;
  packet.yaw_acc = yaw_acc;
  packet.pitch = pitch;
  packet.pitch_vel = pitch_vel;
  packet.pitch_acc = pitch_acc;
  packet.is_empty = is_empty;
  packet.shoot = control && fire;
  send(packet);
}

bool Gimbal::read(uint8_t * buffer, size_t size)
{
  try {
    return serial_.read(buffer, size) == size;
  } catch (const std::exception & e) {
    // tools::logger()->warn("[Gimbal] Failed to read serial: {}", e.what());
    return false;
  }
}

void Gimbal::read_thread()
{
  tools::logger()->info("[Gimbal] read_thread started.");
  int error_count = 0;

  while (!quit_) {
    if (error_count > 5000) {
      error_count = 0;
      tools::logger()->warn("[Gimbal] Too many errors, attempting to reconnect...");
      reconnect();
      continue;
    }

    if (!read(reinterpret_cast<uint8_t *>(&rx_data_), sizeof(rx_data_.head))) {
      error_count++;
      continue;
    }

    if (rx_data_.head[0] != 'S' || rx_data_.head[1] != 'P') {
      error_count++;  // 这里需要增加错误计数，否则帧头不匹配时不会增加计数
      continue;
    }

    if (!read(
          reinterpret_cast<uint8_t *>(&rx_data_) + sizeof(rx_data_.head),
          sizeof(rx_data_) - sizeof(rx_data_.head))) {
      error_count++;
      continue;
    }

    // 直接从packed结构体复制值到临时变量，避免绑定问题
    uint16_t temp_crc16 = rx_data_.crc16;
    if (!tools::check_crc16(reinterpret_cast<uint8_t *>(&rx_data_), sizeof(rx_data_))) {
      tools::logger()->debug("[Gimbal] CRC16 check failed.RX:{}", temp_crc16);
      error_count++;
      continue;
    }

    error_count = 0;
    // 直接从packed结构体复制值到临时变量
    float temp_yaw = rx_data_.yaw;
    float temp_pitch = rx_data_.pitch;
    float temp_yaw_vel = rx_data_.yaw_vel;
    float temp_pitch_vel = rx_data_.pitch_vel;
    float temp_bullet_speed = rx_data_.bullet_speed;
    uint8_t temp_mode = rx_data_.mode;
    int temp_id = rx_data_.id;
    if (
      !std::isfinite(temp_yaw) || !std::isfinite(temp_pitch) || !std::isfinite(temp_yaw_vel) ||
      !std::isfinite(temp_pitch_vel) || !std::isfinite(temp_bullet_speed))
      continue;
    const auto now = std::chrono::steady_clock::now();
    std::lock_guard<std::mutex> lock(mutex_);
    if (
      state_.id != temp_id || static_cast<int>(state_.mode) != temp_mode ||
      now - state_.received > std::chrono::milliseconds(100))
      ++state_.generation;
    state_.received = now;

    // 使用临时变量赋值
    state_.yaw = temp_yaw;
    state_.yaw_vel = temp_yaw_vel;
    state_.pitch = temp_pitch;
    state_.pitch_vel = temp_pitch_vel;
    state_.bullet_speed = temp_bullet_speed;
    state_.id = temp_id;// 添加id字段
    // 删除弹丸剩余量

    switch (temp_mode) {
      case 0:
        mode_ = GimbalMode::IDLE;
        break;
      case 1:
        mode_ = GimbalMode::AUTO_AIM;
        break;
      case 2:
        mode_ = GimbalMode::SMALL_BUFF;
        break;
      case 3:
        mode_ = GimbalMode::BIG_BUFF;
        break;
      default:
        mode_ = GimbalMode::IDLE;
        tools::logger()->warn("[Gimbal] Invalid mode: {}", temp_mode);
        break;
    }
    state_.mode = mode_;
    // 将带时间戳的姿态压入队列，供 q(t) 按图像时刻取姿态（消除时间错位）
    Eigen::Quaterniond q_recv =
      (Eigen::AngleAxisd(temp_yaw, Eigen::Vector3d::UnitZ()) *
       Eigen::AngleAxisd(temp_pitch, Eigen::Vector3d::UnitY())).normalized();
    queue_.push({q_recv, now});
    // // 打印接收云台信息
    // tools::logger()->debug("[Gimbal] Data received successfully. Mode: {}, Yaw: {:.2f}, Pitch: {:.2f},CRC: {}",
    //                 temp_id, static_cast<int>(temp_mode), temp_yaw * 57.3, temp_pitch * 57.3, temp_crc16);
    
  }

  tools::logger()->info("[Gimbal] read_thread stopped.");
}

void Gimbal::reconnect()
{
  int max_retry_count = 10;
  for (int i = 0; i < max_retry_count && !quit_; ++i) {
    tools::logger()->warn("[Gimbal] Reconnecting serial, attempt {}/{}", i + 1, max_retry_count);
    try {
      std::lock_guard<std::mutex> lock(write_mutex_);
      serial_.close();
    } catch (...) {
    }

    try {
      std::lock_guard<std::mutex> lock(write_mutex_);
      serial_.open();  // 尝试重新打开
      tools::logger()->info("[Gimbal] Reconnected serial successfully.");
      break;
    } catch (const std::exception & e) {
      tools::logger()->warn("[Gimbal] Reconnect failed: {}", e.what());
      std::this_thread::sleep_for(std::chrono::seconds(1));
    }
  }
}

}  // namespace io
