// Follows every light sensor of one device against every base station, for the Sensor check
// (lh/sensor_report.hpp). DeviceTracker hands it each sweep with what the filter made of the hits;
// it exists only while somebody looks, and nothing in the tracking reads it.
//
// A sensor that sees nothing isn't necessarily broken: it may face away, be out of the base station's
// view, or be covered. So a missed sweep only counts when the sensor faced the base station while other
// sensors of the device were lit by the same sweep, and a verdict of "dead" needs that from several
// directions (a hand or the device's own body covers one or two of them, not all).
#pragma once

#include <array>
#include <cstdint>
#include <deque>
#include <map>
#include <optional>
#include <vector>

#include <Eigen/Geometry>

#include "lh/optical.hpp"
#include "lh/sensor_report.hpp"
#include "tracking/lighthouse_direct.hpp"
#include "tracking/tracked_object.hpp"

namespace lh::runtime {

class SensorDiagnostics {
 public:
  explicit SensorDiagnostics(const TrackedObjectModel& imuModel);

  // One sweep. frame: as the device reported it. outcome: what the filter did with it. baseFromImu: the
  // device's pose in the base station's frame at the sweep, if known. turnRate: rad/s.
  void OnFrame(const OpticalFrame& frame, const FrameOutcome& outcome,
               const std::optional<Eigen::Isometry3d>& baseFromImu, double turnRate, bool lh2);

  // now: device time. The session adds names, the pose and the base stations' channels.
  SensorReport Report(double now, const Eigen::Isometry3d& imuFromHead) const;

  static constexpr double kRecent = 1.0;          // s: "now" in the report
  // A sweep counts as one a sensor should have seen when it faces the base station within this angle
  // (recordings: 0.4-0.9 of such sweeps hit, falling off fast beyond), ...
  static constexpr double kExpectedCos = 0.5;
  static constexpr double kExpectedRange = 6.0;   // m
  static constexpr int kNeighboursLit = 3;        // ... this many other sensors were hit, ...
  static constexpr double kSlowTurn = 3.0;        // rad/s: ... and the device turned slower than this
  // Verdicts
  static constexpr uint32_t kGoodHits = 60;       // expected sweeps before a sensor can be called good
  static constexpr uint32_t kEnoughSweeps = 300;  // ... and before it can be called weak or dead,
  static constexpr int kEnoughDirections = 4;     // seen from this many directions
  static constexpr double kDeadRate = 0.03;
  static constexpr double kWeakShare = 0.5;       // of the median sensor's hit rate
  // Covered rather than weak: at least this many directions, of this many sweeps each, as good as the median sensor's
  static constexpr int kClearDirections = 2;
  static constexpr uint32_t kDirectionSweeps = 30;
  static constexpr double kClearShare = 0.8;
  static constexpr double kBehindCos = -0.2;      // a hit facing this far away is a reflection
  static constexpr uint32_t kBehindHits = 30;
  static constexpr double kBehindShare = 0.05;    // of the sensor's hits
  static constexpr double kOutlierShare = 0.15;
  static constexpr double kErrorFactor = 4, kErrorFloor = 0.5e-3;  // rad

 private:
  static constexpr double kBucket = 0.25;         // s
  struct Tally {
    SensorLight light;    // counts only
    double errorSq = 0, widthSum = 0;
    uint32_t errors = 0, widths = 0;
    void Add(const Tally& o);
    SensorLight Summary() const;
  };
  struct LinkState {
    std::array<Tally, 2> planes;
    double lastHit = -1e300;
    double incidence = -1;
    bool facing = false;
    Eigen::Vector3d direction = Eigen::Vector3d::Zero();  // IMU frame
    double at = -1e300;   // when incidence and direction were computed
  };
  struct BaseState {
    bool lh2 = false, placed = false;
    Eigen::Vector3d position = Eigen::Vector3d::Zero();   // IMU frame
    std::vector<LinkState> links;                         // per sensor
  };
  struct Bucket {
    double start = 0;
    struct Entry { uint32_t frames = 0, hits = 0; std::vector<Tally> sensors; };
    std::map<uint32_t, Entry> bases;
  };
  struct SensorState {
    struct Cell { uint32_t expected = 0, hit = 0; };
    std::array<Cell, 64> directions{};  // per direction the light came from
  };
  static int DirectionCell(const Eigen::Vector3d& direction);
  static bool InView(const Eigen::Vector3d& inBase, bool lh2, int plane);
  void Judge(SensorReport* report) const;

  std::vector<int> channels_;                             // per sensor, sorted
  std::map<int, size_t> indexOf_;
  std::vector<Eigen::Vector3d> points_, normals_;         // IMU frame
  std::map<uint32_t, BaseState> bases_;
  std::vector<SensorState> sensors_;
  std::deque<Bucket> buckets_;
  double seconds_ = 0, last_ = -1e300, turnRate_ = 0, posedAt_ = -1e300;
};

}  // namespace lh::runtime
