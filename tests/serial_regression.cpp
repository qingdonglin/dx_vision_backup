// Linux pseudo-terminal integration test. This executable never opens a physical port.
#include <fcntl.h>
#include <poll.h>
#include <pty.h>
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
#include "tools/crc.hpp"

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;

namespace
{
void check(bool ok, const char * message)
{
  if (!ok) throw std::runtime_error(message);
}

struct Fixture
{
  int master = -1, slave = -1;
  char name[128]{};
  std::filesystem::path config;
  std::atomic<bool> stop{false}, paused{false};
  std::atomic<int> mode{1};
  std::thread sender;

  explicit Fixture(const std::string & path)
  {
    check(openpty(&master, &slave, name, nullptr, nullptr) == 0, "openpty");
    termios opts{};
    check(tcgetattr(slave, &opts) == 0, "tcgetattr");
    cfmakeraw(&opts);
    check(tcsetattr(slave, TCSANOW, &opts) == 0, "tcsetattr");
    auto root = YAML::LoadFile(path);
    root["auto_fire"] = false;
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
          rx.bullet_speed = 16.5;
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
    check(!tx.shoot && tx.mode != 2, "auto_fire false bypassed");
    return tx;
  }
};
}  // namespace

int main(int argc, char ** argv)
try {
  if (argc != 2) return 2;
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
    session.publish({auto_aim::Target(3, 0, 0.2, 0.1)}, true, epoch);
    bool active = false;
    for (int i = 0; i < 5 && !active; ++i) active = test.read_packet().mode == 1;
    check(active, "fresh confirmed input ignored");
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
  std::cout << "pseudo-terminal guards passed\n";
} catch (const std::exception & e) {
  std::cerr << e.what() << '\n';
  return 1;
}
