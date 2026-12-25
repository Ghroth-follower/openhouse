// lh::SensorReport over the telemetry: {"type":"sensors", ...} (lh/telemetry.hpp). The driver writes it,
// openhouse-overlay reads it. Numbers that repeat per sensor and base station are arrays, to keep it small.
#pragma once

#include <cmath>
#include <string>

#include <nlohmann/json.hpp>

#include "lh/sensor_report.hpp"

namespace lh::telemetry {

namespace sensor_json {
using json = nlohmann::json;

inline json Vec(const std::array<double, 3>& v) { return json::array({v[0], v[1], v[2]}); }
inline std::array<double, 3> Vec(const json& j) {
  if (!j.is_array() || j.size() != 3) return {};
  return {j[0].get<double>(), j[1].get<double>(), j[2].get<double>()};
}

// [expected, seen, hits, used, outliers, grazing, refused, behind, error (rad), width (s)]; the last two -1 for none
inline json Light(const SensorLight& l) {
  return json::array({l.expected, l.expectedHit, l.hits, l.used, l.outliers, l.grazing, l.refused, l.behind, l.error, l.width});
}
inline SensorLight Light(const json& j) {
  SensorLight l;
  if (!j.is_array() || j.size() < 10) return l;
  uint32_t* counts[] = {&l.expected, &l.expectedHit, &l.hits, &l.used, &l.outliers, &l.grazing, &l.refused, &l.behind};
  for (size_t i = 0; i < 8; ++i) *counts[i] = j[i].get<uint32_t>();
  l.error = j[8].get<double>();
  l.width = j[9].get<double>();
  return l;
}
}  // namespace sensor_json

inline nlohmann::json SensorReportJson(const SensorReport& r) {
  using namespace sensor_json;
  json bases = json::array(), sensors = json::array();
  for (const auto& b : r.bases)
    bases.push_back({{"serial", b.serial}, {"channel", b.channel}, {"lh2", b.lh2}, {"placed", b.placed},
                     {"direction", Vec(b.direction)}, {"distance", b.distance}, {"sweeps", b.sweepsPerSecond},
                     {"sensors", b.sensorsPerSweep}, {"total", Light(b.total)}});
  for (const auto& s : r.sensors) {
    json links = json::array();
    for (const auto& l : s.links)
      links.push_back({{"base", l.base}, {"lit", l.lit}, {"hits", l.hitsPerSecond}, {"facing", l.facing},
                       {"incidence", l.incidence}, {"direction", Vec(l.direction)},
                       {"planes", json::array({Light(l.planes[0]), Light(l.planes[1])})}, {"recent", Light(l.recent)}});
    sensors.push_back({{"channel", s.channel}, {"p", Vec(s.position)}, {"n", Vec(s.normal)}, {"verdict", int(s.verdict)},
                       {"litBy", s.litBy}, {"directions", s.directions}, {"clear", s.clearDirections}, {"progress", s.progress},
                       {"total", Light(s.total)}, {"links", links}});
  }
  return {{"type", "sensors"}, {"serial", r.serial}, {"model", r.model}, {"renderModel", r.renderModel},
          {"seconds", r.seconds}, {"tracking", r.tracking}, {"still", r.still},
          {"q", json::array({r.orientation[0], r.orientation[1], r.orientation[2], r.orientation[3]})},
          {"typicalRate", r.typicalRate}, {"typicalError", r.typicalError}, {"bases", bases}, {"sensors", sensors}};
}

// Throws nlohmann::json's exceptions on values of the wrong type.
inline SensorReport ParseSensorReport(const nlohmann::json& j) {
  using namespace sensor_json;
  SensorReport r;
  r.serial = j.value("serial", ""); r.model = j.value("model", ""); r.renderModel = j.value("renderModel", "");
  r.seconds = j.value("seconds", 0.0); r.tracking = j.value("tracking", false); r.still = j.value("still", false);
  if (const auto q = j.find("q"); q != j.end() && q->is_array() && q->size() == 4)
    for (size_t i = 0; i < 4; ++i) r.orientation[i] = (*q)[i].get<double>();
  r.typicalRate = j.value("typicalRate", -1.0); r.typicalError = j.value("typicalError", -1.0);
  for (const auto& b : j.value("bases", json::array())) {
    SensorReport::Base x;
    x.serial = b.value("serial", ""); x.channel = b.value("channel", "");
    x.lh2 = b.value("lh2", false); x.placed = b.value("placed", false);
    x.direction = Vec(b.value("direction", json())); x.distance = b.value("distance", 0.0);
    x.sweepsPerSecond = b.value("sweeps", 0.0); x.sensorsPerSweep = b.value("sensors", 0.0);
    x.total = Light(b.value("total", json()));
    r.bases.push_back(std::move(x));
  }
  for (const auto& s : j.value("sensors", json::array())) {
    SensorReport::Sensor x;
    x.channel = s.value("channel", 0); x.position = Vec(s.value("p", json())); x.normal = Vec(s.value("n", json()));
    const int verdict = s.value("verdict", 0);
    if (verdict >= 0 && verdict <= int(SensorVerdict::Inaccurate)) x.verdict = SensorVerdict(verdict);
    x.litBy = s.value("litBy", 0); x.directions = s.value("directions", 0); x.clearDirections = s.value("clear", 0); x.progress = s.value("progress", 0.0);
    x.total = Light(s.value("total", json()));
    for (const auto& l : s.value("links", json::array())) {
      SensorReport::Link y;
      y.base = l.value("base", -1);
      if (y.base < 0 || size_t(y.base) >= r.bases.size()) continue;
      y.lit = l.value("lit", false); y.hitsPerSecond = l.value("hits", 0.0); y.facing = l.value("facing", false);
      y.incidence = l.value("incidence", -1.0); y.direction = Vec(l.value("direction", json()));
      if (const auto planes = l.find("planes"); planes != l.end() && planes->is_array() && planes->size() == 2)
        for (size_t i = 0; i < 2; ++i) y.planes[i] = Light((*planes)[i]);
      y.recent = Light(l.value("recent", json()));
      x.links.push_back(y);
    }
    r.sensors.push_back(std::move(x));
  }
  return r;
}

}  // namespace lh::telemetry
