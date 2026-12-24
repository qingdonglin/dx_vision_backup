// Linux pseudo-terminal integration test. This executable never opens a physical port.
#include <arpa/inet.h>
#include <fcntl.h>
#include <poll.h>
#include <pty.h>
#include <sys/socket.h>
#include <termios.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <thread>

#include "src/mpc_session.hpp"
#include "tasks/auto_aim/multithread/commandgener.hpp"
#include "tools/crc.hpp"

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;

namespace
{
void check(bool ok, const char * message)
{
  if (!ok) throw std::runtime_error(message);
}

nlohmann::json read_plot(int udp)
{
  pollfd pfd{udp, POLLIN, 0};
  check(poll(&pfd, 1, 300) > 0, "missing plot data");
  char buffer[8192];
  const auto count = recv(udp, buffer, sizeof(buffer), 0);
  check(count > 0, "empty plot packet");
  return nlohmann::json::parse(buffer, buffer + count);
}

void expect_distance(int udp, double expected, bool mpc)
{
  const auto deadline = Clock::now() + 500ms;
  do {
    const auto data = read_plot(udp);
    if (data.contains("plan_yaw") != mpc) continue;
    const double distance = data.at("armor_distance");
    check(data.at("armor_distance_valid") == int(distance > 0), "wrong distance flag");
    if (std::abs(distance - expected) > 1e-8) continue;
    if (expected > 0 && mpc)
      check(std::abs(data.at("distance").get<double>() - expected - 0.2) < 1e-8,
            "target center and plate mixed up");
    std::cout << (mpc ? "MPC" : "MT") << " armor_distance=" << distance
              << " valid=" << data.at("armor_distance_valid") << '\n';
    return;
  } while (Clock::now() < deadline);
  throw std::runtime_error("unexpected plate distance or stale Plot sample");
}

struct Fixture
{
  int master = -1, slave = -1;
  char name[128]{};
  std::filesystem::path config;
  std::atomic<bool> stop{false}, paused{false};
  std::atomic<int> mode{1};
  std::atomic<float> speed{16.5};
  std::thread sender;
  bool fire_allowed = false;

  explicit Fixture(const std::string & path, bool fire_enabled = false)
  {
    check(openpty(&master, &slave, name, nullptr, nullptr) == 0, "openpty");
    termios opts{};
    check(tcgetattr(slave, &opts) == 0, "tcgetattr");
    cfmakeraw(&opts);
    check(tcsetattr(slave, TCSANOW, &opts) == 0, "tcsetattr");
    auto root = YAML::LoadFile(path);
    root["auto_fire"] = fire_enabled;
    fire_allowed = fire_enabled;
    root["com_port"] = std::string(name);
    config =
      std::filesystem::temp_directory_path() / ("dx_serial_" + std::to_string(getpid()) + ".yaml");
    std::ofstream file(config);
    file << root;
    file.close();
    check(bool(file), "write test config");
    sender = std::thread([this] {
      while (!stop) {
        if (!paused) {
          io::GimbalToVision rx{};
          rx.mode = mode.load();
          rx.id = 1;
          rx.bullet_speed = speed.load();
          rx.crc16 = tools::get_crc16(reinterpret_cast<uint8_t *>(&rx), sizeof(rx) - 2);
          if (::write(master, &rx, sizeof(rx)) != sizeof(rx)) break;
        }
        std::this_thread::sleep_for(4ms);
      }
    });
  }

  ~Fixture()
  {
    stop = true;
    if (sender.joinable()) sender.join();
    close(slave);
    close(master);
    std::error_code ec;
    std::filesystem::remove(config, ec);
  }

  io::VisionToGimbal read_packet()
  {
    io::VisionToGimbal tx{};
    auto * bytes = reinterpret_cast<uint8_t *>(&tx);
    std::size_t have = 0;
    while (have < sizeof(tx)) {
      pollfd pfd{master, POLLIN, 0};
      check(poll(&pfd, 1, 300) > 0, "missing serial heartbeat");
      const auto n = read(master, bytes + have, sizeof(tx) - have);
      check(n > 0, "short read");
      have += n;
    }
    check(
      tx.head[0] == 'S' && tx.head[1] == 'P' && tools::check_crc16(bytes, sizeof(tx)), "bad CRC");
    check(fire_allowed || (!tx.shoot && tx.mode != 2), "auto_fire false bypassed");
    return tx;
  }
};
}  // namespace

int main(int argc, char ** argv)
try {
  if (argc != 2) return 2;
  for (float speed : {0.0f, 16.5f}) {
    // Legacy behavior permits the planner request with actual or fallback speed.
    Fixture assumed(argv[1], true);
    assumed.speed = speed;
    auto_aim::Planner planner(assumed.config.string());
    io::Gimbal gimbal(assumed.config.string());
    auto_aim::MpcSession session(gimbal, planner);
    session.publish({auto_aim::Target(3, 0, 0.2, 0.1)}, true, gimbal.state().generation);
    bool active = false;
    for (int i = 0; i < 5 && !active; ++i) {
      const auto packet = assumed.read_packet();
      active = packet.mode == 2 && packet.shoot && !packet.is_empty &&
               std::abs(packet.pitch) > 1e-3;
    }
    check(active && !session.failed(), "legacy actual/fallback speed request failed");
  }
  Fixture test(argv[1]);
  auto_aim::Planner planner(test.config.string());
  io::Gimbal gimbal(test.config.string());
  const auto t = Clock::now();
  check(gimbal.try_q(t).has_value() && gimbal.try_q(t).has_value(), "bracket reuse failed");
  check(!gimbal.try_q(t - 1s), "backward pose extrapolation");
  gimbal.send(true, true, 0, 0, 0, 0, 0, 0, false);
  check(test.read_packet().mode == 1, "serial fire guard");
  gimbal.send(true, false, NAN, 0, 0, 0, 0, 0, false);
  check(test.read_packet().mode == 0, "nonfinite output accepted");
  {
    auto_aim::MpcSession session(gimbal, planner);
    check(test.read_packet().mode == 0, "non-idle startup");
    const auto epoch = gimbal.state().generation;
    session.publish({auto_aim::Target(3, 0, 0.2, 0.1)}, false, epoch);
    check(test.read_packet().mode == 0, "unconfirmed control");
    test.speed = 0;
    std::this_thread::sleep_for(10ms);
    session.publish({auto_aim::Target(3, 0, 0.2, 0.1)}, true, epoch);
    bool active = false;
    for (int i = 0; i < 5 && !active; ++i) active = test.read_packet().mode == 1;
    check(active, "zero-speed feedback prevented tracking");
    for (int i = 0; i < 13; ++i) test.read_packet();
    auto expired = test.read_packet();
    check(expired.mode == 0 && expired.is_empty, "stale target reused");
    test.mode = 0;
    std::this_thread::sleep_for(20ms);
    session.publish({auto_aim::Target(3, 0, 0.2, 0.1)}, true, epoch);
    for (int i = 0; i < 4; ++i) check(test.read_packet().mode == 0, "IDLE bypass");
    test.mode = 1;
    std::this_thread::sleep_for(20ms);
    for (int i = 0; i < 4; ++i) check(test.read_packet().mode == 0, "old generation revived");
    test.paused = true;
    const auto start = Clock::now();
    check(!gimbal.try_q(start + 1s), "missing pose accepted");
    check(Clock::now() - start < 200ms, "unbounded pose wait");
    check(!session.failed(), "worker failure");
  }
  auto last = test.read_packet();
  while (true) {
    pollfd pfd{test.master, POLLIN, 0};
    if (poll(&pfd, 1, 20) <= 0) break;
    last = test.read_packet();
  }
  check(last.mode == 0 && last.is_empty && !last.shoot, "missing final stop");
  // With mode IDLE and zero speed, diagnostic planning must still be visible.
  test.speed = 0;
  test.mode = 0;
  test.paused = false;
  std::this_thread::sleep_for(20ms);
  const int udp = socket(AF_INET, SOCK_DGRAM, 0);
  check(udp >= 0, "UDP test socket");
  sockaddr_in endpoint{};
  endpoint.sin_family = AF_INET;
  endpoint.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  check(bind(udp, reinterpret_cast<sockaddr *>(&endpoint), sizeof(endpoint)) == 0, "UDP test bind");
  socklen_t length = sizeof(endpoint);
  check(getsockname(udp, reinterpret_cast<sockaddr *>(&endpoint), &length) == 0, "UDP test port");
  {
    tools::Plotter plotter("127.0.0.1", ntohs(endpoint.sin_port));
    auto_aim::MpcSession session(gimbal, planner, &plotter);
    session.publish({auto_aim::Target(3, 0, 0.2, 0.1)}, false, gimbal.state().generation);
    bool visible = false;
    for (int i = 0; i < 6 && !visible; ++i) {
      const auto data = read_plot(udp);
      check(data.at("armor_distance_valid") == 0 && data.at("armor_distance") == 0,
            "unconfirmed target reported as valid");
      visible = std::abs(data.at("plan_pitch").get<double>()) > 1e-3;
      check(data.at("output_control") == 0 && data.at("fire") == 0, "debug sent control");
      check(test.read_packet().mode == 0, "debug serial output");
      if (visible)
        check(
          data.at("planning_speed") == 22 && data.at("debug_assumed_speed") == 1,
          "missing speed assumption");
    }
    check(visible && !session.failed(), "diagnostic plan suppressed");
    for (double d : {0.5, 2.8, 3.0, 3.25}) {
      session.publish({auto_aim::Target(d + 0.2, 0, 0.2, 0.1)}, true, gimbal.state().generation);
      expect_distance(udp, d, true);
    }
    session.clear();
    expect_distance(udp, 0, true);
  }
  {
    tools::Plotter plotter("127.0.0.1", ntohs(endpoint.sin_port));
    auto_aim::Shooter shooter(test.config.string());
    auto_aim::Aimer aimer(test.config.string());
    auto_aim::multithread::CommandGener worker(shooter, aimer, gimbal, plotter, true);
    const auto push = [&](double d) {
      auto_aim::Target target(d + 0.2, 0, 0.2, 0.1);
      worker.push({target}, target.timestamp(), 16.5, Eigen::Vector3d::Zero());
      expect_distance(udp, d, false);
    };
    push(0.5);
    push(2.8);
    check(aimer.armor_distance() == 0, "idle preview changed active selection");
    test.mode = 1;
    std::this_thread::sleep_for(30ms);
    push(3.0);
    push(3.25);
    worker.push({}, Clock::now(), 16.5, Eigen::Vector3d::Zero());
    expect_distance(udp, 0, false);
    push(0.5);
    expect_distance(udp, 0, false);  // Expiry without another push.
  }
  close(udp);
  std::cout << "pseudo-terminal guards passed\n";
} catch (const std::exception & e) {
  std::cerr << e.what() << '\n';
  return 1;
}
