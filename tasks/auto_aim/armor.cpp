#include "armor.hpp"

#include <algorithm>
#include <cmath>
#include <opencv2/opencv.hpp>
#include <stdexcept>

namespace auto_aim
{
Lightbar::Lightbar(const cv::RotatedRect & rotated_rect, std::size_t id)
: id(id), rotated_rect(rotated_rect)
{
  std::vector<cv::Point2f> corners(4);
  rotated_rect.points(&corners[0]);
  std::sort(corners.begin(), corners.end(), [](const cv::Point2f & a, const cv::Point2f & b) {
    return a.y < b.y;
  });

  center = rotated_rect.center;
  top = (corners[0] + corners[1]) / 2;
  bottom = (corners[2] + corners[3]) / 2;
  top2bottom = bottom - top;

  points.emplace_back(top);
  points.emplace_back(bottom);

  width = cv::norm(corners[0] - corners[1]);
  angle = std::atan2(top2bottom.y, top2bottom.x);
  angle_error = std::abs(angle - CV_PI / 2);
  length = cv::norm(top2bottom);
  ratio = length / width;
}

//传统构造函数
Armor::Armor(const Lightbar & left, const Lightbar & right)
: left(left), right(right), duplicated(false)
{
  color = left.color;
  center = (left.center + right.center) / 2;

  points.emplace_back(left.top);
  points.emplace_back(right.top);
  points.emplace_back(right.bottom);
  points.emplace_back(left.bottom);

  auto left2right = right.center - left.center;
  auto width = cv::norm(left2right);
  auto max_lightbar_length = std::max(left.length, right.length);
  auto min_lightbar_length = std::min(left.length, right.length);
  ratio = width / max_lightbar_length;
  side_ratio = max_lightbar_length / min_lightbar_length;

  auto roll = std::atan2(left2right.y, left2right.x);
  auto left_rectangular_error = std::abs(left.angle - roll - CV_PI / 2);
  auto right_rectangular_error = std::abs(right.angle - roll - CV_PI / 2);
  rectangular_error = std::max(left_rectangular_error, right_rectangular_error);
}

namespace
{
std::vector<cv::Point2f> shifted(std::vector<cv::Point2f> points, cv::Point2f offset)
{
  if (points.size() != 4) throw std::invalid_argument("Armor requires four corners");
  for (auto & point : points) point += offset;
  return points;
}
}  // namespace

Armor::Armor(int class_id, float confidence, const cv::Rect & box, std::vector<cv::Point2f> corners)
: Armor(class_id, confidence, box, std::move(corners), cv::Point2f{})
{
}

Armor::Armor(
  int class_id, float confidence, const cv::Rect & box, std::vector<cv::Point2f> corners,
  cv::Point2f offset)
: points(shifted(std::move(corners), offset)), class_id(class_id), box(box), confidence(confidence)
{
  center = (points[0] + points[1] + points[2] + points[3]) / 4;
  const auto left_edge = points[3] - points[0];
  const auto right_edge = points[2] - points[1];
  const double long_side = std::max(cv::norm(left_edge), cv::norm(right_edge));
  const double short_side = std::min(cv::norm(left_edge), cv::norm(right_edge));
  const double width = std::max(cv::norm(points[0] - points[1]), cv::norm(points[3] - points[2]));
  ratio = long_side > 0 ? width / long_side : 0;
  side_ratio = short_side > 0 ? long_side / short_side : 0;
  const auto baseline = (points[1] + points[2]) / 2 - (points[0] + points[3]) / 2;
  const double roll = std::atan2(baseline.y, baseline.x);
  const auto error = [roll](cv::Point2f edge) {
    return std::abs(std::atan2(edge.y, edge.x) - roll - CV_PI / 2);
  };
  rectangular_error = std::max(error(left_edge), error(right_edge));
  if (class_id >= 0 && static_cast<std::size_t>(class_id) < armor_properties.size())
    std::tie(color, name, type) = armor_properties[class_id];
}

Armor::Armor(
  int color_id, int num_id, float confidence, const cv::Rect & box,
  std::vector<cv::Point2f> corners)
: Armor(color_id, num_id, confidence, box, std::move(corners), cv::Point2f{})
{
}

Armor::Armor(
  int color_id, int num_id, float confidence, const cv::Rect & box,
  std::vector<cv::Point2f> corners, cv::Point2f offset)
: Armor(-1, confidence, box, std::move(corners), offset)
{
  color = color_id == 0 ? Color::blue : color_id == 1 ? Color::red : Color::extinguish;
  if (num_id >= 0 && num_id < static_cast<int>(ArmorName::not_armor))
    name = num_id == 0 ? ArmorName::sentry : ArmorName(num_id > 5 ? num_id : num_id - 1);
  type = num_id == 1 ? ArmorType::big : ArmorType::small;
}

}  // namespace auto_aim
