#include <algorithm>
#include <chrono>
#include <iostream>
#include <vector>

#include "tasks/auto_aim/planner/planner.hpp"
#include "tools/logger.hpp"

int main(int argc, char ** argv)
{
  if (argc != 2) return 2;
  tools::logger()->set_level(spdlog::level::err);
  auto_aim::Planner planner(argv[1]);
  auto_aim::Target target(3.0, 3.141592653589793, 0.2, 0.1);
  using Clock = std::chrono::steady_clock;
  std::vector<double> times;
  double checksum = 0;
  for (int i = 0; i < 1100; ++i) {
    target.predict(0.01);
    const auto start = Clock::now();
    const auto plan = planner.plan(target, 16.5);
    const auto elapsed = std::chrono::duration<double, std::micro>(Clock::now() - start).count();
    if (i >= 100) times.push_back(elapsed);
    checksum += plan.yaw + plan.pitch;
  }
  std::sort(times.begin(), times.end());
  std::cout << "samples=" << times.size() << " median_us=" << times[times.size() / 2]
            << " p95_us=" << times[(times.size() - 1) * 95 / 100] << " checksum=" << checksum
            << '\n';
}
