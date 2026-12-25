// What each light sensor of one device sees: which base stations light it, from where, how well,
// and whether the sensor itself looks healthy (openhouse-overlay's Sensor check page).
//
// Plain data. runtime/sensor_diagnostics.hpp fills it while somebody asks (Session::DiagnoseSensors);
// common/sensor_report_json.hpp carries it over the telemetry.
//
// Everything is in the device's head frame: the frame of its pose and of its SteamVR render model.
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace lh {

// How a sensor looks after what was seen of it since the check started.
enum class SensorVerdict {
  Untested,    // not enough yet: it hasn't faced a base station long enough, or from enough directions
  Good,
  Covered,     // as good as the others from some directions, but misses the light from others: something is in the way there
  Weak,        // misses far more sweeps than the device's other sensors, from wherever the light comes
  Dead,        // faced base stations from several directions while its neighbours were lit, and saw (almost) nothing
  Reflection,  // gets light that can't have come straight from the base station
  Inaccurate,  // its hits don't fit the pose the other sensors agree on
};
const char* ToString(SensorVerdict);

// What became of a sensor's hits. Rates are per sweep it could have seen.
struct SensorLight {
  // Sweeps the sensor should have seen: it faced the base station, inside its view and reach, the device
  // turned slowly, and other sensors were lit by the same sweep.
  uint32_t expected = 0;
  uint32_t expectedHit = 0;  // of those, the ones it did see
  uint32_t hits = 0;         // every hit, expected or not
  uint32_t used = 0;         // hits the tracking used
  uint32_t outliers = 0;     // left out: they contradicted the other sensors
  uint32_t grazing = 0;      // left out: the light came in too flat (over ~72 degrees off the sensor's normal)
  uint32_t refused = 0;      // the whole sweep was refused
  uint32_t behind = 0;       // hits while facing well away from the base station: reflected light
  // The angle between where the hit was and where the pose puts the sensor (after the update), RMS in
  // radians; negative without any.
  double error = -1;
  double width = -1;         // mean pulse width in seconds, 1.0 light only (2.0 sensors don't report one); negative: none

  double Rate() const { return expected ? double(expectedHit) / expected : -1; }
};

struct SensorReport {
  struct Base {
    uint32_t id = 0;
    std::string serial;     // "LHB-XXXXXXXX"
    std::string channel;
    bool lh2 = false;
    bool placed = false;    // direction and distance are known
    std::array<double, 3> direction{};  // unit, from the device towards the base station
    double distance = 0;    // m
    double sweepsPerSecond = 0;         // sweeps that lit the device, last second
    double sensorsPerSweep = 0;         // last second
    SensorLight total;      // every sensor together, since the check started
  };
  // One sensor and one base station.
  struct Link {
    int base = 0;           // index into bases
    bool lit = false;       // hit within the last second
    double hitsPerSecond = 0;
    bool facing = false;    // could see it now (its normal and the base station's view; not what's in between)
    double incidence = -1;  // rad between the sensor's normal and the light, now; negative: not known
    std::array<double, 3> direction{};  // unit, from the sensor towards the base station, now
    SensorLight planes[2];  // since the check started, per sweep plane (1.0: horizontal / vertical rotor)
    SensorLight recent;     // both planes, last second
  };
  struct Sensor {
    int channel = 0;        // the hardware's sensor number
    std::array<double, 3> position{}, normal{};
    SensorVerdict verdict = SensorVerdict::Untested;
    int litBy = 0;          // base stations hitting it within the last second
    int directions = 0;     // distinct directions it faced a base station from,
    int clearDirections = 0;  // and of those, the ones it saw as well from as the device's other sensors do
    double progress = 0;    // 0..1 to a verdict
    SensorLight total;      // every base station, since the check started
    std::vector<Link> links;  // only base stations that have lit the device
  };

  std::string serial, model, renderModel;
  double seconds = 0;       // of light looked at since the check started
  bool tracking = false;    // there is a pose, so facing, directions and errors are known
  bool still = false;       // hardly turning: turn it to test more sensors
  std::array<double, 4> orientation{1, 0, 0, 0};  // world from head, w x y z
  double typicalRate = -1;  // the median sensor's hit rate, -1 not known yet
  double typicalError = -1; // rad
  std::vector<Base> bases;
  std::vector<Sensor> sensors;
};

}  // namespace lh
