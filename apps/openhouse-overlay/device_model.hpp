// The 3D shape of a device for the Sensor check page: its SteamVR render model, read from the user's own
// SteamVR install (openhouse ships none), or a rough hull around its sensors when there isn't one.
#pragma once

#include <array>
#include <filesystem>
#include <string>
#include <vector>

#include "lh/sensor_report.hpp"

namespace openhouse::overlay {

struct DeviceModel {
  using Point = std::array<float, 3>;
  struct Vertex { Point p, n; };
  std::vector<Vertex> triangles;  // three each, metres, the device's head frame
  bool fromSteamVR = false;
  std::string note;               // where it came from, or why there's no SteamVR model
  double sensorGap = -1;          // m: how far the sensors sit from the surface (median); large: the model doesn't fit
};

// A Wavefront OBJ's triangles (faces fanned; normals from the file, else per face). Appends to *out.
bool LoadObj(const std::filesystem::path& path, std::vector<DeviceModel::Vertex>* out);
// The convex hull of the sensors.
std::vector<DeviceModel::Vertex> SensorHull(const std::vector<std::array<double, 3>>& points);
// renderModel: "{driver}name" or "name", as SteamVR has it.
DeviceModel LoadDeviceModel(const lh::SensorReport& report);

}  // namespace openhouse::overlay
