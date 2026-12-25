#include "device_model.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <fstream>
#include <iterator>
#include <string_view>

#include "platform/platform.hpp"
#include "runtime/model_scale.hpp"

namespace openhouse::overlay {
namespace {
namespace fs = std::filesystem;
using Point = DeviceModel::Point;
using Vertex = DeviceModel::Vertex;

Point Sub(const Point& a, const Point& b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
Point Cross(const Point& a, const Point& b) {
  return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}
float Dot(const Point& a, const Point& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
float Length(const Point& a) { return std::sqrt(Dot(a, a)); }
Point Unit(const Point& a) {
  const float n = Length(a);
  return n > 1e-12f ? Point{a[0] / n, a[1] / n, a[2] / n} : Point{0, 1, 0};
}

void Triangle(const Point& a, const Point& b, const Point& c, std::vector<Vertex>* out) {
  const Point n = Unit(Cross(Sub(b, a), Sub(c, a)));
  out->push_back({a, n}); out->push_back({b, n}); out->push_back({c, n});
}

std::string_view Word(std::string_view* line) {
  const size_t a = line->find_first_not_of(" \t\r");
  if (a == std::string_view::npos) { *line = {}; return {}; }
  const size_t b = std::min(line->find_first_of(" \t\r", a), line->size());
  const std::string_view w = line->substr(a, b - a);
  line->remove_prefix(b);
  return w;
}

// from_chars: a locale with a decimal comma mustn't change how the file reads.
bool Floats(std::string_view line, Point* p) {
  for (float& v : *p) {
    std::string_view w = Word(&line);
    if (!w.empty() && w[0] == '+') w.remove_prefix(1);
    if (w.empty() || std::from_chars(w.data(), w.data() + w.size(), v).ec != std::errc() || !std::isfinite(v)) return false;
  }
  return true;
}

// The distance from a point to a triangle's nearest point.
float Distance(const Point& p, const Point& a, const Point& b, const Point& c) {
  // Ericson, Real-Time Collision Detection 5.1.5
  const Point ab = Sub(b, a), ac = Sub(c, a), ap = Sub(p, a);
  const auto at = [&](float v, float w) {
    return Length(Sub(p, {a[0] + v * ab[0] + w * ac[0], a[1] + v * ab[1] + w * ac[1], a[2] + v * ab[2] + w * ac[2]}));
  };
  const float d1 = Dot(ab, ap), d2 = Dot(ac, ap);
  if (d1 <= 0 && d2 <= 0) return at(0, 0);
  const Point bp = Sub(p, b);
  const float d3 = Dot(ab, bp), d4 = Dot(ac, bp);
  if (d3 >= 0 && d4 <= d3) return at(1, 0);
  const float vc = d1 * d4 - d3 * d2;
  if (vc <= 0 && d1 >= 0 && d3 <= 0) return at(d1 / (d1 - d3), 0);
  const Point cp = Sub(p, c);
  const float d5 = Dot(ab, cp), d6 = Dot(ac, cp);
  if (d6 >= 0 && d5 <= d6) return at(0, 1);
  const float vb = d5 * d2 - d1 * d6;
  if (vb <= 0 && d2 >= 0 && d6 <= 0) return at(0, d2 / (d2 - d6));
  const float va = d3 * d6 - d5 * d4;
  if (va <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0) {
    const float w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
    return at(1 - w, w);
  }
  const float sum = va + vb + vc;
  return sum > 0 ? at(vb / sum, vc / sum) : at(0, 0);
}

// "{htc}vr_tracker_vive_3_0" -> drivers/htc/resources/rendermodels/vr_tracker_vive_3_0, "x" -> resources/rendermodels/x.
fs::path ModelDirectory(const std::string& name, std::string* leaf) {
  std::string resources;
  *leaf = name;
  if (!name.empty() && name[0] == '{') {
    const size_t end = name.find('}');
    if (end == std::string::npos) return {};
    resources = lh::runtime::DriverResourceDirectory(name.substr(1, end - 1));
    *leaf = name.substr(end + 1);
  } else if (const std::string steamvr = lh::platform::SteamVRDirectory(); !steamvr.empty()) {
    resources = steamvr + "/resources";
  }
  // A device's config names it: only a plain folder name, never a path.
  if (resources.empty() || leaf->empty() || leaf->find_first_of("/\\:") != std::string::npos || leaf->find("..") != std::string::npos) return {};
  return lh::platform::FsPath(resources) / "rendermodels" / lh::platform::FsPath(*leaf);
}
}  // namespace

bool LoadObj(const fs::path& path, std::vector<Vertex>* out) {
  std::ifstream in(path, std::ios::binary);
  if (!in) return false;
  std::vector<Point> points, normals;
  std::vector<Vertex> found;
  std::string text;
  while (std::getline(in, text)) {
    std::string_view line = text;
    const std::string_view kind = Word(&line);
    Point p{};
    if (kind == "v" || kind == "vn") {
      if (!Floats(line, &p)) return false;
      (kind == "v" ? points : normals).push_back(p);
    } else if (kind == "f") {
      struct Corner { int v = 0, n = 0; };
      std::vector<Corner> corners;
      for (std::string_view w; !(w = Word(&line)).empty();) {
        // v, v/vt, v//vn or v/vt/vn; negative counts back from the last one
        const auto number = [](std::string_view s, size_t count) {
          int i = 0;
          std::from_chars(s.data(), s.data() + s.size(), i);
          return i < 0 ? int(count) + i : i - 1;
        };
        const size_t slash = w.find('/'), last = w.rfind('/');
        Corner c{number(w.substr(0, slash), points.size()), -1};
        if (slash != std::string_view::npos && last != slash) c.n = number(w.substr(last + 1), normals.size());
        if (c.v < 0 || size_t(c.v) >= points.size()) return false;
        corners.push_back(c);
      }
      for (size_t i = 2; i < corners.size(); ++i) {
        const Corner t[3] = {corners[0], corners[i - 1], corners[i]};
        Triangle(points[size_t(t[0].v)], points[size_t(t[1].v)], points[size_t(t[2].v)], &found);
        for (size_t k = 0; k < 3; ++k)
          if (t[k].n >= 0 && size_t(t[k].n) < normals.size()) found[found.size() - 3 + k].n = Unit(normals[size_t(t[k].n)]);
      }
    }
  }
  out->insert(out->end(), found.begin(), found.end());
  return !found.empty();
}

std::vector<Vertex> SensorHull(const std::vector<std::array<double, 3>>& sensors) {
  // At most 32 points: every plane through three of them with all the others on one side is a face.
  std::vector<Point> p;
  for (const auto& s : sensors) p.push_back({float(s[0]), float(s[1]), float(s[2])});
  std::vector<Vertex> out;
  for (size_t i = 0; i < p.size(); ++i)
    for (size_t j = i + 1; j < p.size(); ++j)
      for (size_t k = j + 1; k < p.size(); ++k) {
        const Point cross = Cross(Sub(p[j], p[i]), Sub(p[k], p[i]));
        if (Length(cross) < 1e-8f) continue;
        const Point n = Unit(cross);
        bool above = false, below = false;
        for (const auto& q : p) {
          const float d = Dot(n, Sub(q, p[i]));
          above |= d > 1e-5f;
          below |= d < -1e-5f;
        }
        if (above && below) continue;
        // Wound to face outwards
        if (above) Triangle(p[i], p[k], p[j], &out);
        else Triangle(p[i], p[j], p[k], &out);
      }
  return out;
}

DeviceModel LoadDeviceModel(const lh::SensorReport& report) {
  DeviceModel model;
  std::string leaf;
  std::error_code ec;
  const fs::path dir = ModelDirectory(report.renderModel, &leaf);
  if (!dir.empty() && fs::is_directory(dir, ec)) {
    const fs::path whole = dir / lh::platform::FsPath(leaf + ".obj");
    if (!LoadObj(whole, &model.triangles))
      // In parts only (a controller's body, buttons, trigger ...): all of them, as they rest.
      for (const auto& e : fs::directory_iterator(dir, ec))
        if (e.path().extension() == ".obj") LoadObj(e.path(), &model.triangles);
  }
  model.fromSteamVR = !model.triangles.empty();
  model.note = report.renderModel;
  if (!model.fromSteamVR) {
    std::vector<std::array<double, 3>> points;
    for (const auto& s : report.sensors) points.push_back(s.position);
    model.triangles = SensorHull(points);
    return model;
  }
  std::vector<float> gaps;
  for (const auto& s : report.sensors) {
    const Point p{float(s.position[0]), float(s.position[1]), float(s.position[2])};
    float best = 1e9f;
    for (size_t i = 0; i + 2 < model.triangles.size(); i += 3)
      best = std::min(best, Distance(p, model.triangles[i].p, model.triangles[i + 1].p, model.triangles[i + 2].p));
    gaps.push_back(best);
  }
  if (!gaps.empty()) {
    std::nth_element(gaps.begin(), gaps.begin() + long(gaps.size() / 2), gaps.end());
    model.sensorGap = gaps[gaps.size() / 2];
  }
  return model;
}

}  // namespace openhouse::overlay
