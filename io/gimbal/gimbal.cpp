#include "gimbal.hpp"

#include "tools/crc.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/yaml.hpp"

namespace io
{
Gimbal::Gimbal(const std::string & config_path)
{
  auto yaml = tools::load(config_path);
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
    exit(1);
  }

  thread_ = std::thread(&Gimbal::read_thread, this);

  tools::logger()->info("[Gimbal] Initialized successfully.");
    // 等待电控送来前两帧姿态，初始化插值用的前后帧（仿 CBoard::imu_at）
  queue_.pop(data_ahead_);
  queue_.pop(data_behind_);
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

Eigen::Quaterniond Gimbal::q(std::chrono::steady_clock::time_point t)
{
  // 按时间取姿态：从队列里找 t 时刻前后的两帧，四元数插值。
  // 消除"用最新姿态解释滞后图像"的时间错位 —— 云台一动，静止目标不再被算成在动。
  if (std::get<1>(data_behind_) < t) data_ahead_ = data_behind_;

  while (true) {
    queue_.pop(data_behind_);
    if (std::get<1>(data_behind_) > t) break;
    data_ahead_ = data_behind_;
  }

  Eigen::Quaterniond q_a = std::get<0>(data_ahead_).normalized();
  Eigen::Quaterniond q_b = std::get<0>(data_behind_).normalized();
  auto t_a = std::get<1>(data_ahead_);
  auto t_b = std::get<1>(data_behind_);
  auto t_c = t;
  std::chrono::duration<double> t_ab = t_b - t_a;
  std::chrono::duration<double> t_ac = t_c - t_a;

  auto k = t_ac / t_ab;
  Eigen::Quaterniond q_c = q_a.slerp(k, q_b).normalized();
  return q_c;
}

void Gimbal::send(io::VisionToGimbal VisionToGimbal)
{
  tx_data_.mode = VisionToGimbal.mode;
  tx_data_.yaw = VisionToGimbal.yaw;
  tx_data_.yaw_vel = VisionToGimbal.yaw_vel;
  tx_data_.yaw_acc = VisionToGimbal.yaw_acc;
  tx_data_.pitch = VisionToGimbal.pitch;
  tx_data_.pitch_vel = VisionToGimbal.pitch_vel;
  tx_data_.pitch_acc = VisionToGimbal.pitch_acc;
  tx_data_.is_empty = VisionToGimbal.is_empty;
  tx_data_.shoot = VisionToGimbal.shoot;
  tx_data_.crc16 = tools::get_crc16(
    reinterpret_cast<uint8_t *>(&tx_data_), sizeof(tx_data_) - sizeof(tx_data_.crc16));

  try {
    serial_.write(reinterpret_cast<uint8_t *>(&tx_data_), sizeof(tx_data_));
  } catch (const std::exception & e) {
    tools::logger()->warn("[Gimbal] Failed to write serial: {}", e.what());
  }
}

void Gimbal::send(
  bool control, bool fire, float yaw, float yaw_vel, float yaw_acc, float pitch, float pitch_vel,
  float pitch_acc, bool is_empty)
{
  tx_data_.mode = control ? (fire ? 2 : 1) : 0;
  tx_data_.yaw = yaw;
  tx_data_.yaw_vel = yaw_vel;
  tx_data_.yaw_acc = yaw_acc;
  tx_data_.pitch = pitch;
  tx_data_.pitch_vel = pitch_vel;
  tx_data_.pitch_acc = pitch_acc;
  tx_data_.is_empty = is_empty;
  tx_data_.shoot = fire;
  tx_data_.crc16 = tools::get_crc16(
    reinterpret_cast<uint8_t *>(&tx_data_), sizeof(tx_data_) - sizeof(tx_data_.crc16));

  try {
    serial_.write(reinterpret_cast<uint8_t *>(&tx_data_), sizeof(tx_data_));
  } catch (const std::exception & e) {
    tools::logger()->warn("[Gimbal] Failed to write serial: {}", e.what());
  }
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

    auto t = std::chrono::steady_clock::now();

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
    int temp_id = rx_data_.id;// 添加id字段
        
    std::lock_guard<std::mutex> lock(mutex_);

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
      // 将带时间戳的姿态压入队列，供 q(t) 按图像时刻取姿态（消除时间错位）
    Eigen::Quaterniond q_recv =
      (Eigen::AngleAxisd(temp_yaw, Eigen::Vector3d::UnitZ()) *
       Eigen::AngleAxisd(temp_pitch, Eigen::Vector3d::UnitY())).normalized();
    queue_.push({q_recv, std::chrono::steady_clock::now()});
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
      serial_.close();
      std::this_thread::sleep_for(std::chrono::seconds(1));
    } catch (...) {
    }

    try {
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
