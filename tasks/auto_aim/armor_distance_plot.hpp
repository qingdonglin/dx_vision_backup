#pragma once

#include <cmath>
#include <nlohmann/json.hpp>

namespace auto_aim
{
// Report the unclamped table input in metres. Clear both channels on lost observations.
inline void add_armor_distance(nlohmann::json & data, double distance_m)
{
  const bool valid = std::isfinite(distance_m) && distance_m > 0;
  data["armor_distance"] = valid ? distance_m : 0.0;
  data["armor_distance_valid"] = int(valid);
}
}  // namespace auto_aim
