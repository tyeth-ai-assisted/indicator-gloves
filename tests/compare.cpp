// Re-run the firmware classifier from a Glove Ride Log CSV. No phone or BLE
// code is involved. Stdout is a timeline that can be plotted or diffed.
#include "Motion.h"
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <stdexcept>
using namespace glove;

const char *names[] = {"grip", "ready", "turn", "brake", "accel", "fault"};

struct Replay {
  const unsigned period;
  Motion motion;
  unsigned filled = 0;
  Vec accel{}, gyro{};
  Mode previous = Mode::Fault;
  bool learned = false;

  explicit Replay(unsigned hz) : period(hz ? 1000000/hz : 0) {}

  void reset() {
    motion.reset();
    previous = Mode::Fault;
    filled = 0;
    learned = false;
    accel = gyro = {};
  }

  void classify(unsigned long long at, unsigned us, Vec a, Vec g) {
    motion.sample(a, g, us * 1e-6f);
    if (motion.mode == previous && motion.travelKnown == learned) return;
    previous = motion.mode;
    learned = motion.travelKnown;
    std::cout << at << ',' << (period ? 1000000/period : 0) << ','
              << names[int(previous)] << ',' << learned << '\n';
  }

  // Time-weighted boxcar. A reading spans the preceding interval. Split
  // that interval over bucket boundaries so a 208 Hz clock also works.
  void add(unsigned long long at, unsigned dt, Vec a, Vec g) {
    if (!period) return classify(at, dt, a, g);
    while (dt) {
      unsigned step = dt < period-filled ? dt : period-filled;
      accel = accel + a*float(step);
      gyro = gyro + g*float(step);
      filled += step;
      dt -= step;
      if (filled == period) {
        classify(at-dt, period, accel*(1.f/period), gyro*(1.f/period));
        accel = gyro = {};
        filled = 0;
      }
    }
  }
};

int main(int argc, char **argv) {
  if (argc != 2) {
    std::cerr << "Usage: compare ride.csv > transitions.csv\n";
    return 1;
  }
  std::ifstream input(argv[1]);
  std::string line, lastSensor;
  if (!std::getline(input, line) || line.find("phone_ms,link,segment,sensor_us,elapsed_us,seq,missing,interval_us,sensor,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,") != 0) {
    std::cerr << "Expected Glove Ride Log CSV\n";
    return 1;
  }
  Replay runs[] = {Replay(0), Replay(100), Replay(50), Replay(20)};
  unsigned long long at = 0;
  unsigned row = 1;
  std::cout << "timeline_us,hz_or_0_for_native,state,learned\n";
  try {
    while (std::getline(input, line)) {
      ++row;
      std::istringstream in(line);
      std::string fields[19];
      for (auto &field : fields)
        if (!std::getline(in,field,',')) throw std::runtime_error("Incomplete row");
      unsigned dt = std::stoul(fields[7]);
      at += dt;
      bool boundary = !dt || dt > 30000 || fields[6] != "0" || fields[8] != lastSensor;
      lastSensor = fields[8];
      if (boundary) {
        for (auto &run : runs) run.reset();
        continue;
      }
      Vec a{std::stof(fields[9]), std::stof(fields[10]), std::stof(fields[11])};
      Vec g{std::stof(fields[12]), std::stof(fields[13]), std::stof(fields[14])};
      for (auto &run : runs) run.add(at, dt, a, g);
    }
  } catch (const std::exception &e) {
    std::cerr << "CSV row " << row << ": " << e.what() << '\n';
    return 1;
  }
  return row > 1 ? 0 : 1;
}
