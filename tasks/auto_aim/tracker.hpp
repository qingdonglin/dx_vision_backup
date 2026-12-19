#ifndef AUTO_AIM__TRACKER_HPP
#define AUTO_AIM__TRACKER_HPP

#include <Eigen/Dense>
#include <chrono>
#include <filesystem>
#include <list>
#include <string>

#include "armor.hpp"
#include "solver.hpp"
#include "target.hpp"
#include "tasks/omniperception/perceptron.hpp"
#include "tools/thread_safe_queue.hpp"

namespace auto_aim
{
class Tracker
{
public:
  Tracker(const std::string & config_path, Solver & solver);

  std::string state() const;
  void reset();

  std::list<Target> track(
    std::list<Armor> & armors, std::chrono::steady_clock::time_point t, int id = 0,
    bool use_enemy_color = true);

  std::tuple<omniperception::DetectionResult, std::list<Target>> track(
    const std::vector<omniperception::DetectionResult> & detection_queue, std::list<Armor> & armors,
    std::chrono::steady_clock::time_point t, int id = 0, bool use_enemy_color = true);

  bool set_enemy_color(int id);
  Color get_enemy_color() const;

private:
  // Read only on the tracking thread, once per changed file, never in Target::predict().
  std::string config_path_;
  std::filesystem::file_time_type noise_mtime_{};
  std::chrono::steady_clock::time_point next_noise_check_{};
  bool noise_file_missing_ = false;
  EkfNoise noise_;
  void refresh_noise();

  Solver & solver_;
  Color enemy_color_, configured_color_;
  bool invalid_id_logged_ = false;
  double match_distance_ = 0.6;
  int min_detect_count_;
  int max_temp_lost_count_;
  int detect_count_;
  int temp_lost_count_;
  int outpost_max_temp_lost_count_;
  int normal_temp_lost_count_;
  std::string state_, pre_state_;
  Target target_;
  std::chrono::steady_clock::time_point last_timestamp_;
  ArmorPriority omni_target_priority_;
  cv::Point2f img_center_;  // 图像中心坐标

  void state_machine(bool found);
  void prepare(
    std::list<Armor> & armors, std::chrono::steady_clock::time_point t, int id,
    bool use_enemy_color);

  bool set_target(std::list<Armor> & armors, std::chrono::steady_clock::time_point t);

  bool update_target(std::list<Armor> & armors, std::chrono::steady_clock::time_point t);
};

}  // namespace auto_aim

#endif  // AUTO_AIM__TRACKER_HPP
