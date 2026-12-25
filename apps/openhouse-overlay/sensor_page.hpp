// openhouse-overlay's Sensor check page: every light sensor of a device on its 3D model, which base stations
// light it, from where and how well, and whether it looks healthy (lh/sensor_report.hpp).
#pragma once

#include <functional>
#include <string>

#include "device_view.hpp"
#include "telemetry_client.hpp"

namespace openhouse::overlay {

class SensorPage {
 public:
  using DeviceNamer = std::function<std::string(const viewer::Device&)>;
  using Notify = std::function<void(const std::string&, bool error)>;
  // selected: the device shown, shared with the Devices page.
  void Draw(viewer::TelemetryClient& client, double now, std::string* selected, const DeviceNamer& name, const Notify& notify);

 private:
  enum class Colors { State, Lit, Rate, Error };
  void Toolbar(viewer::TelemetryClient& client, double now, std::string* selected, const DeviceNamer& name, const Notify& notify);
  void View(const lh::SensorReport& r, ImVec2 size);
  void Legend(const lh::SensorReport& r) const;
  void SensorTable(const lh::SensorReport& r, float height);
  void BaseTable(const lh::SensorReport& r) const;
  void Details(const lh::SensorReport& r);
  void Guide(const lh::SensorReport& r) const;
  ImU32 SensorColor(const lh::SensorReport& r, const lh::SensorReport::Sensor& s) const;

  DeviceView view_;
  std::string modelFor_, watching_;
  double asked_ = -1e9, since_ = 0;
  uint64_t connection_ = 0, seen_ = 0;
  double heard_ = -1e9;     // when the last report came
  int sensor_ = -1;         // the channel selected, -1 none
  Colors colors_ = Colors::State;
  bool allRays_ = true, turnWithDevice_ = true, solid_ = true;
};

// The report as a spreadsheet: one row per sensor, base station and sweep plane. "" when written, else why not.
std::string SaveSensorReport(const lh::SensorReport& report, const std::string& path);

}  // namespace openhouse::overlay
