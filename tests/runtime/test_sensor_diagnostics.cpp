// The Sensor check (runtime/sensor_diagnostics.hpp): what it calls a sensor that works, is covered, dead, sees
// reflections or is out of place; that watching changes nothing in the tracking; and what the page reads.
#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <limits>
#include <map>
#include <random>
#include <sstream>
#include <thread>

#include "common/sensor_report_json.hpp"
#include "common/test_paths.hpp"
#include "device_model.hpp"
#include "lh/angles.hpp"
#include "lh/session.hpp"
#include "platform/platform.hpp"
#include "runtime/sensor_diagnostics.hpp"

namespace lh::runtime {
namespace {

constexpr int kSensors = 24;
constexpr double kNone = std::numeric_limits<double>::quiet_NaN();

// Sensors evenly over a 4 cm ball, facing outwards. Channel = point.
TrackedObjectModel Ball() {
  TrackedObjectModel m;
  for (int i = 0; i < kSensors; ++i) {
    const double y = 1 - 2 * (i + 0.5) / kSensors, r = std::sqrt(1 - y * y), a = i * 2.399963;
    const std::array<double, 3> n{r * std::cos(a), y, r * std::sin(a)};
    m.normals.push_back(n);
    m.points.push_back({0.04 * n[0], 0.04 * n[1], 0.04 * n[2]});
    m.channelToIndex[i] = i;
  }
  return m;
}

// The ball turning in the middle of four base stations. sees: whether a sensor that could be lit is, and may add
// hits of its own; error: its hits' error, rad.
struct Simulation {
  using Sees = std::function<bool(int sensor, double cos, int base)>;
  using Error = std::function<double(int sensor)>;
  TrackedObjectModel model = Ball();
  SensorDiagnostics diagnostics{model};
  double time = 100;
  bool turning = true;
  int bases = 4;
  std::mt19937 random{7};

  void Run(double seconds, const Sees& sees, const Error& error = [](int) { return 1e-4; }, bool posed = true) {
    std::uniform_real_distribution<double> chance(0, 1);
    int step = 0;
    for (const double end = time + seconds; time < end; time += 0.0025, ++step) {
      const int base = step % bases;
      const double t = turning ? time - 100 : 0;
      const Eigen::Quaterniond worldFromImu(Eigen::AngleAxisd(0.9 * t, Eigen::Vector3d::UnitY()) * Eigen::AngleAxisd(0.37 * t, Eigen::Vector3d::UnitX()));
      // On a circle of 2 m, 1 m up, each looking at the ball
      const double a = kTwoPi * base / 4;
      const Eigen::Vector3d at(2 * std::cos(a), 1, 2 * std::sin(a));
      Eigen::Isometry3d worldFromBase = Eigen::Isometry3d::Identity();
      worldFromBase.linear() = Eigen::Quaterniond::FromTwoVectors(-Eigen::Vector3d::UnitZ(), -at).toRotationMatrix();
      worldFromBase.translation() = at;
      const Eigen::Isometry3d baseFromImu = worldFromBase.inverse() * Eigen::Isometry3d(worldFromImu);
      const Eigen::Vector3d toBase = worldFromImu.inverse() * at;
      OpticalFrame frame;
      frame.baseSerial = 0x100u + unsigned(base);
      frame.axis = (step / bases) % 2;
      frame.syncTime = time;
      FrameOutcome outcome;
      for (int i = 0; i < kSensors; ++i) {
        const double cos = Eigen::Vector3d(model.normals[size_t(i)].data()).dot(toBase.normalized());
        if (!sees(i, cos, base) || (cos > 0 && chance(random) > 0.85)) continue;
        OpticalSample s;
        s.sensor = i;
        s.time = time;
        frame.samples.push_back(s);
        const double e = posed ? error(i) : kNone;
        outcome.samples.push_back({i, cos < 0.3 ? FrameOutcome::Fate::Grazing : e > 1e-3 ? FrameOutcome::Fate::Outlier : FrameOutcome::Fate::Used, e});
      }
      diagnostics.OnFrame(frame, outcome, posed ? std::optional(baseFromImu) : std::nullopt, turning ? 0.97 : 0, true);
    }
  }
  SensorReport Report() const { return diagnostics.Report(time, Eigen::Isometry3d::Identity()); }
};

bool Facing(int, double cos, int) { return cos > 0.35; }

TEST(SensorDiagnostics, CallsAWorkingDeviceGood) {
  Simulation s;
  s.Run(60, Facing);
  const auto r = s.Report();
  ASSERT_EQ(r.sensors.size(), size_t(kSensors));
  ASSERT_EQ(r.bases.size(), 4u);
  EXPECT_TRUE(r.tracking);
  EXPECT_NEAR(r.typicalRate, 0.85, 0.05);
  for (const auto& x : r.sensors) {
    EXPECT_EQ(x.verdict, SensorVerdict::Good) << x.channel;
    EXPECT_NEAR(x.total.error, 1e-4, 1e-6) << x.channel;
  }
  for (const auto& b : r.bases) EXPECT_NEAR(b.distance, std::sqrt(5.0), 0.01);
}

TEST(SensorDiagnostics, FindsTheDeadSensorAndOnlyThat) {
  Simulation s;
  s.Run(60, [](int i, double cos, int base) { return i != 5 && Facing(i, cos, base); });
  for (const auto& x : s.Report().sensors) EXPECT_EQ(x.verdict, x.channel == 5 ? SensorVerdict::Dead : SensorVerdict::Good) << x.channel;
}

TEST(SensorDiagnostics, TellsACoveredSensorFromAWeakOne) {
  Simulation s;
  std::mt19937 random(3);
  s.Run(120, [&](int i, double cos, int base) {
    if (i == 5) return Facing(i, cos, base) && cos > 0.86;                       // only straight on: covered around it
    if (i == 9) return Facing(i, cos, base) && random() % 100 < 20;              // from everywhere, a fifth of it
    return Facing(i, cos, base);
  });
  const auto r = s.Report();
  EXPECT_EQ(r.sensors[9].verdict, SensorVerdict::Weak);
  EXPECT_NE(r.sensors[5].verdict, SensorVerdict::Dead);
  EXPECT_NE(r.sensors[5].verdict, SensorVerdict::Good);
}

// Lying still, a sensor that faces a base station and sees nothing may just be covered: no verdict.
TEST(SensorDiagnostics, WantsSeveralDirectionsBeforeCallingItDead) {
  Simulation s;
  s.turning = false;
  s.Run(60, [](int i, double cos, int base) { return i % 3 != 0 && Facing(i, cos, base); });
  const auto r = s.Report();
  EXPECT_TRUE(r.still);
  int faced = 0;
  for (const auto& x : r.sensors) {
    EXPECT_NE(x.verdict, SensorVerdict::Dead) << x.channel;
    EXPECT_NE(x.verdict, SensorVerdict::Weak) << x.channel;
    if (x.channel % 3 == 0 && x.total.expected > 300) { ++faced; EXPECT_EQ(x.verdict, SensorVerdict::Untested); EXPECT_LT(x.progress, 1); }
  }
  EXPECT_GT(faced, 0) << "the test should cover a sensor that faces a base station";
}

TEST(SensorDiagnostics, NamesReflectionsAndSensorsOutOfPlace) {
  Simulation s;
  s.Run(60, [](int i, double cos, int base) { return Facing(i, cos, base) || (i == 7 && cos < -0.4); }, [](int i) { return i == 11 ? 2e-3 : 1e-4; });
  for (const auto& x : s.Report().sensors)
    EXPECT_EQ(x.verdict, x.channel == 7 ? SensorVerdict::Reflection : x.channel == 11 ? SensorVerdict::Inaccurate : SensorVerdict::Good) << x.channel;
}

TEST(SensorDiagnostics, CountsWhatLightsItNow) {
  Simulation s;
  s.turning = false;
  s.Run(5, Facing);
  auto r = s.Report();
  for (const auto& x : r.sensors)
    for (const auto& l : x.links) {
      EXPECT_NEAR(Eigen::Vector3d(l.direction.data()).norm(), 1, 1e-9);
      const double cos = std::cos(l.incidence);
      EXPECT_NEAR(cos, Eigen::Vector3d(l.direction.data()).dot(Eigen::Vector3d(x.normal.data())), 1e-9);
      if (cos > 0.4) { EXPECT_TRUE(l.lit); EXPECT_NEAR(l.hitsPerSecond, 85, 15); }
      if (cos < 0.3) EXPECT_FALSE(l.lit);
    }
  // One base station goes dark
  s.bases = 3;
  s.Run(3, Facing);
  r = s.Report();
  EXPECT_EQ(r.bases[3].sweepsPerSecond, 0);
  EXPECT_GT(r.bases[0].sweepsPerSecond, 50);
  for (const auto& x : r.sensors) EXPECT_FALSE(x.links[3].lit);
}

TEST(SensorDiagnostics, WithoutAPoseItOnlyCountsHits) {
  Simulation s;
  s.Run(20, Facing, [](int) { return 0.; }, false);
  const auto r = s.Report();
  EXPECT_FALSE(r.tracking);
  for (const auto& x : r.sensors) {
    EXPECT_EQ(x.total.expected, 0u);
    EXPECT_GT(x.total.hits, 0u);
    EXPECT_LT(x.total.error, 0);
    for (const auto& l : x.links) EXPECT_LT(l.incidence, 0);
  }
}

TEST(SensorDiagnostics, SurvivesTheTelemetry) {
  Simulation s;
  s.Run(20, Facing);
  auto r = s.Report();
  r.serial = "LHR-1"; r.model = "Tracker \"x\""; r.renderModel = "{htc}vr_tracker_vive_3_0"; r.bases[1].channel = "7";
  const auto line = telemetry::SensorReportJson(r).dump();
  const auto back = telemetry::ParseSensorReport(nlohmann::json::parse(line));
  EXPECT_EQ(telemetry::SensorReportJson(back).dump(), line);
  EXPECT_EQ(back.sensors.size(), r.sensors.size());
  EXPECT_EQ(back.sensors[3].links[2].planes[1].hits, r.sensors[3].links[2].planes[1].hits);
  EXPECT_LT(line.size(), 200000u);
  // Another version's message, or a broken one, is no crash: bad values throw (telemetry_client.cpp catches), missing ones default
  EXPECT_NO_THROW(telemetry::ParseSensorReport(nlohmann::json::parse(R"({"type":"sensors","sensors":[{"verdict":99,"links":[{"base":4}]}]})")));
  EXPECT_THROW(telemetry::ParseSensorReport(nlohmann::json::parse(R"({"sensors":[{"channel":"x"}]})")), nlohmann::json::exception);
}

// ---- recordings ----

struct Recorded { std::map<std::string, SensorReport> reports; std::vector<std::string> trace; };

Recorded RunCapture(const std::string& capture, bool diagnose) {
  Recorded out;
  const auto trace = std::filesystem::temp_directory_path() /
                     ("lh-test-sensors-" + std::to_string(lh::platform::ProcessId()) + (diagnose ? "-on" : "-off") + ".jsonl");
  SessionOptions options;
  options.replayPath = TestCapture(capture + "/input.lhraw");
  options.replayRealtime = false;
  options.roomMapPath = "";
  options.replayTracePath = trace.string();
  auto session = Session::Create(options);
  std::string error;
  EXPECT_TRUE(session->Start(&error)) << error;
  const auto ask = [&] {
    if (!diagnose) return;
    for (const auto& u : session->Updates())
      if (auto r = session->DiagnoseSensors(u.serial)) out.reports[u.serial] = std::move(*r);
  };
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(120);
  while (!session->Finished() && std::chrono::steady_clock::now() < deadline) {
    ask();
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  ask();
  session->Stop();
  session.reset();
  std::ifstream in(trace);
  for (std::string line; std::getline(in, line);) out.trace.push_back(line);
  in.close();
  std::filesystem::remove(trace);
  return out;
}

TEST(SensorDiagnosticsReplay, WatchingDoesNotChangeTheTracking) {
#ifndef LH_TEST_USB
  GTEST_SKIP() << "replay built without USB/capture layer";
#endif
  if (!std::filesystem::exists(TestCapture("lh2-one-controller/input.lhraw"))) GTEST_SKIP();
  const auto on = RunCapture("lh2-one-controller", true), off = RunCapture("lh2-one-controller", false);
  ASSERT_GT(off.trace.size(), 1000u);
  ASSERT_EQ(on.trace.size(), off.trace.size());
  for (size_t i = 0; i < on.trace.size(); ++i) ASSERT_EQ(on.trace[i], off.trace[i]) << "pose " << i;
  // A healthy Index controller in four 2.0 base stations' light
  ASSERT_EQ(on.reports.size(), 1u);
  const auto& r = on.reports.begin()->second;
  EXPECT_EQ(r.bases.size(), 4u);
  EXPECT_GE(r.sensors.size(), 20u);
  int good = 0;
  for (const auto& s : r.sensors) {
    good += s.verdict == SensorVerdict::Good;
    EXPECT_TRUE(s.verdict == SensorVerdict::Good || s.verdict == SensorVerdict::Untested) << s.channel << " " << ToString(s.verdict);
    EXPECT_LT(s.total.error, 0.5e-3) << s.channel;
  }
  EXPECT_GE(good, 18);
}

// ---- the 3D model ----

TEST(SensorCheckModel, ReadsObjFacesOfEveryKind) {
  const auto path = std::filesystem::temp_directory_path() / ("lh-test-model-" + std::to_string(lh::platform::ProcessId()) + ".obj");
  {
    std::ofstream f(path, std::ios::binary);
    f << "# a square, then a triangle with relative indices\r\nmtllib x.mtl\r\nv 0 0 0\r\nv 1 0 0\r\nv 1 1 0\r\nv 0 1 0\r\nvt 0 0\r\nvn 0 0 1\r\n"
         "f 1/1/1 2/1/1 3/1/1 4/1/1\r\nf -4//1 -3//1 -2//1\r\nf 1\r\n";
  }
  std::vector<openhouse::overlay::DeviceModel::Vertex> v;
  EXPECT_TRUE(openhouse::overlay::LoadObj(path, &v));
  EXPECT_EQ(v.size(), 9u) << "two triangles for the square, one for the other";
  for (const auto& x : v) { EXPECT_FLOAT_EQ(x.n[2], 1); EXPECT_LE(x.p[0], 1); }
  // A face with a corner that isn't there: a broken file, nothing of it is used
  std::ofstream(path, std::ios::binary | std::ios::app) << "f 1 2 99\n";
  EXPECT_FALSE(openhouse::overlay::LoadObj(path, &v));
  EXPECT_EQ(v.size(), 9u);
  std::filesystem::remove(path);
  EXPECT_FALSE(openhouse::overlay::LoadObj(path, &v));
}

TEST(SensorCheckModel, HullIsClosedAndFacesOut) {
  const auto ball = Ball();
  const auto v = openhouse::overlay::SensorHull(ball.points);
  ASSERT_EQ(v.size(), size_t(3 * (2 * kSensors - 4))) << "a triangulated hull of n points in general position";
  double volume = 0;
  for (size_t i = 0; i < v.size(); i += 3) {
    const Eigen::Vector3f a(v[i].p.data()), b(v[i + 1].p.data()), c(v[i + 2].p.data());
    volume += double(a.dot(b.cross(c))) / 6;
    EXPECT_GT(Eigen::Vector3f(v[i].n.data()).dot(a), 0);
  }
  const double sphere = 4.0 / 3 * lh::kTwoPi / 2 * 0.04 * 0.04 * 0.04;
  EXPECT_GT(volume, 0.6 * sphere);
  EXPECT_LT(volume, sphere);
  // Too few sensors, or all in one plane: no crash
  openhouse::overlay::SensorHull({});
  openhouse::overlay::SensorHull({{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {1, 1, 0}, {2, 1, 0}});
}

}  // namespace
}  // namespace lh::runtime
