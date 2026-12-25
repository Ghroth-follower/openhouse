#include "sensor_page.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <vector>

#include <nlohmann/json.hpp>

#include "common/i18n.hpp"
#include "common/ui_theme.hpp"
#include "lh/angles.hpp"
#include "lh/bug_report.hpp"
#include "platform/platform.hpp"

namespace openhouse::overlay {
namespace {
using lh::SensorLight;
using lh::SensorReport;
using lh::SensorVerdict;
using nlohmann::json;

constexpr ImU32 kMuted = IM_COL32(120, 126, 138, 255), kOrange = IM_COL32(240, 140, 60, 255);

const char* VerdictName(SensorVerdict v) {
  switch (v) {
    case SensorVerdict::Good: return TR("Good");
    case SensorVerdict::Covered: return TR("Partly covered");
    case SensorVerdict::Weak: return TR("Weak");
    case SensorVerdict::Dead: return TR("No signal");
    case SensorVerdict::Reflection: return TR("Reflections");
    case SensorVerdict::Inaccurate: return TR("Inaccurate");
    default: return TR("Not tested");
  }
}

const char* VerdictHelp(SensorVerdict v) {
  switch (v) {
    case SensorVerdict::Good: return TR("Sees the light it should, where it should.");
    case SensorVerdict::Covered:
      return TR("As good as the others from some directions, but misses light from others: most likely a hand, a strap or your body was in the way. Test again with nothing near it.");
    case SensorVerdict::Weak:
      return TR("Misses far more light than the others, whichever way it comes. If nothing covered it (a hand, a strap, your body, dirt), the sensor is failing. Clean it and test again off your body.");
    case SensorVerdict::Dead:
      return TR("Faced base stations from several directions and saw nothing while the sensors around it did. If nothing covers it, it's probably broken.");
    case SensorVerdict::Reflection:
      return TR("Gets light while facing away from the base station: it bounces off something shiny (a mirror, a window, the floor). That's the room, not the sensor.");
    case SensorVerdict::Inaccurate:
      return TR("Its light doesn't fit where the other sensors put the device: reflections, a scratched or lifted cover, or a sensor out of place.");
    default: return TR("Hasn't faced a base station for long enough, or from enough directions. Keep turning the device.");
  }
}

ImU32 VerdictColor(SensorVerdict v) {
  switch (v) {
    case SensorVerdict::Good: return lh::ui::kGreen;
    case SensorVerdict::Covered: return IM_COL32(168, 190, 96, 255);
    case SensorVerdict::Weak: return lh::ui::kYellow;
    case SensorVerdict::Dead: return lh::ui::kRed;
    case SensorVerdict::Reflection: case SensorVerdict::Inaccurate: return kOrange;
    default: return kMuted;
  }
}

// The base stations' own colours, apart from the states' green, yellow and red; past the fourth they share a
// grey and go by their label, which is always there.
ImU32 BaseColor(size_t index) {
  static constexpr ImU32 kColors[] = {IM_COL32(57, 135, 229, 255), IM_COL32(217, 89, 38, 255), IM_COL32(144, 133, 233, 255), IM_COL32(213, 81, 129, 255)};
  return index < std::size(kColors) ? kColors[index] : IM_COL32(170, 176, 188, 255);
}

// The report lists them by hardware id, but a base station can join later: numbered by serial, they'd shift. By channel.
std::vector<size_t> BaseOrder(const SensorReport& r) {
  std::vector<size_t> order(r.bases.size());
  for (size_t i = 0; i < order.size(); ++i) order[i] = i;
  std::stable_sort(order.begin(), order.end(), [&](size_t a, size_t b) {
    const std::string &x = r.bases[a].channel, &y = r.bases[b].channel;
    return x.size() != y.size() ? x.size() < y.size() : x < y;
  });
  return order;
}
size_t Slot(const std::vector<size_t>& order, int base) { return size_t(std::find(order.begin(), order.end(), size_t(base)) - order.begin()); }

std::string BaseLabel(const SensorReport::Base& b) {
  const auto dash = b.serial.find('-');
  const std::string serial = dash == std::string::npos ? b.serial : b.serial.substr(dash + 1);
  return b.channel.empty() ? serial : lh::i18n::Fmt(TR("Channel %s"), b.channel.c_str());
}

// Dark to bright blue, for amounts.
ImU32 Ramp(double v) {
  const float t = float(std::clamp(v, 0.0, 1.0));
  const auto mix = [&](int a, int b) { return int(float(a) + t * float(b - a)); };
  return IM_COL32(mix(28, 150), mix(52, 205), mix(92, 255), 255);
}

std::string Percent(double v) { return v < 0 ? "-" : lh::i18n::Fmt("%.0f%%", 100 * v); }
std::string Milliradians(double v) { return v < 0 ? "-" : lh::i18n::Fmt("%.2f", 1000 * v); }
double LeftOut(const SensorLight& l) {
  const uint32_t n = l.used + l.outliers + l.grazing + l.refused;
  return n ? double(l.outliers) / n : -1;
}
SensorLight Sum(const SensorLight& a, const SensorLight& b) {
  SensorLight o;
  o.expected = a.expected + b.expected; o.expectedHit = a.expectedHit + b.expectedHit; o.hits = a.hits + b.hits; o.used = a.used + b.used;
  o.outliers = a.outliers + b.outliers; o.grazing = a.grazing + b.grazing; o.refused = a.refused + b.refused; o.behind = a.behind + b.behind;
  const double na = a.error >= 0 ? a.used + a.outliers : 0, nb = b.error >= 0 ? b.used + b.outliers : 0;
  if (na + nb > 0) o.error = std::sqrt((na * a.error * a.error + nb * b.error * b.error) / (na + nb));
  const double wa = a.width >= 0 ? a.hits : 0, wb = b.width >= 0 ? b.hits : 0;
  if (wa + wb > 0) o.width = (wa * a.width + wb * b.width) / (wa + wb);
  return o;
}

void Swatch(ImU32 color) {
  const ImVec2 p = ImGui::GetCursorScreenPos();
  const float h = ImGui::GetTextLineHeight(), r = h * 0.32f;
  ImGui::GetWindowDrawList()->AddCircleFilled(ImVec2(p.x + r, p.y + h / 2), r, color);
  ImGui::Dummy(ImVec2(r * 2, h));
  ImGui::SameLine(0, h * 0.35f);
}

void Hint(const char* text) {
  if (!ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled | ImGuiHoveredFlags_DelayShort)) return;
  if (!ImGui::BeginTooltip()) return;
  ImGui::PushTextWrapPos(ImGui::GetFontSize() * 28);
  ImGui::TextUnformatted(text);
  ImGui::PopTextWrapPos();
  ImGui::EndTooltip();
}

// A column header with an explanation.
void Header(const char* const* names, const char* const* hints, int n) {
  ImGui::TableNextRow(ImGuiTableRowFlags_Headers);
  for (int i = 0; i < n; ++i) {
    if (!ImGui::TableSetColumnIndex(i)) continue;
    ImGui::PushID(i);
    ImGui::TableHeader(names[i]);
    if (hints[i]) Hint(hints[i]);
    ImGui::PopID();
  }
}

const SensorReport::Sensor* Find(const SensorReport& r, int channel) {
  for (const auto& s : r.sensors) if (s.channel == channel) return &s;
  return nullptr;
}
}  // namespace

std::string SaveSensorReport(const SensorReport& r, const std::string& path) {
  // Always a point for decimals, whatever the system's language
  std::ostringstream out;
  out.imbue(std::locale::classic());
  const auto light = [&](const SensorLight& l) {
    out << l.expected << ',' << l.expectedHit << ',';
    if (l.expected) out << 100 * l.Rate();
    out << ',' << l.hits << ',' << l.used << ',' << l.outliers << ',' << l.grazing << ',' << l.refused << ',' << l.behind << ',';
    if (l.error >= 0) out << 1000 * l.error;
    out << ',';
    if (l.width >= 0) out << 1e6 * l.width;
  };
  out << "device,model,seconds,sensor,state,directions tested,directions clear,base station,channel,base generation,plane,incidence now (deg),lit now,"
         "expected sweeps,seen,hit rate (%),hits,used,left out,too flat,sweep refused,from behind,angle error RMS (mrad),pulse width (us)\n";
  static constexpr const char* kNames[] = {"not tested", "good", "partly covered", "weak", "no signal", "reflections", "inaccurate"};
  std::string model = r.model;
  std::replace(model.begin(), model.end(), ',', ' ');
  std::replace(model.begin(), model.end(), '"', ' ');
  for (const auto& s : r.sensors) {
    const auto start = [&] {
      out << r.serial << ',' << model << ',' << r.seconds << ',' << s.channel << ',' << kNames[size_t(s.verdict)] << ',' << s.directions << ',' << s.clearDirections << ',';
    };
    start();
    out << "all,,,both,,," ;
    light(s.total);
    out << '\n';
    for (const auto& l : s.links)
      for (int plane = 0; plane < 2; ++plane) {
        const auto& b = r.bases[size_t(l.base)];
        start();
        out << b.serial << ',' << b.channel << ',' << (b.lh2 ? "2.0" : "1.0") << ',' << plane + 1 << ',';
        if (l.incidence >= 0) out << l.incidence * lh::kDegreesPerRadian;
        out << ',' << (l.lit ? "yes" : "no") << ',';
        light(l.planes[plane]);
        out << '\n';
      }
  }
  std::error_code ec;
  const auto file = lh::platform::FsPath(path);
  std::filesystem::create_directories(file.parent_path(), ec);
  std::ofstream f(file, std::ios::binary);
  f << out.str();
  f.close();
  return f ? "" : "can't write " + path;
}

void SensorPage::Draw(viewer::TelemetryClient& client, double now, std::string* selected, const DeviceNamer& name, const Notify& notify) {
  const auto& s = client.Current();
  const viewer::Device* device = nullptr;
  for (const auto& d : s.devices) if (d.serial == *selected) device = &d;
  // Nothing chosen yet: a tracked device rather than one that's off
  if (!device)
    for (const auto& d : s.devices)
      if (!device || (d.connected && !device->connected)) device = &d;
  if (!client.Connected() || !device) { ImGui::TextDisabled("%s", client.Connected() ? TR("No devices") : TR("Not connected")); return; }
  *selected = device->serial;

  // The driver sends reports for 5 s after each of these.
  if (watching_ != device->serial || connection_ != client.ConnectionGeneration()) {
    if (watching_ != device->serial) sensor_ = -1;
    watching_ = device->serial;
    connection_ = client.ConnectionGeneration();
    since_ = now;
    asked_ = -1e9;
  }
  if (now - asked_ > 1) {
    asked_ = now;
    client.SendCommand(json{{"cmd", "sensors"}, {"serial", watching_}, {"on", true}}.dump());
  }
  if (client.SensorReports() != seen_) { seen_ = client.SensorReports(); heard_ = now; }
  Toolbar(client, now, selected, name, notify);

  const SensorReport& r = client.Sensors();
  if (r.serial != watching_ || now - heard_ > 3 || r.sensors.empty()) {
    if (now - since_ < 3) ImGui::TextDisabled("%s", TR("Waiting for the driver..."));
    else if (!device->connected) ImGui::TextWrapped("%s", TR("This device is off. Turn it on to check its sensors."));
    else ImGui::TextWrapped("%s", TR("The driver sends no sensor data. It may be older than this app: update openhouse and restart SteamVR."));
    return;
  }
  // The model again when the device changes, or its configuration came with another one
  const std::string model = r.serial + " " + r.renderModel;
  if (model != modelFor_) {
    modelFor_ = model;
    view_.SetModel(LoadDeviceModel(r));
  }

  const float gap = ImGui::GetStyle().ItemSpacing.x;
  const float guide = ImGui::GetFrameHeight() * 1.25f + ImGui::GetTextLineHeightWithSpacing() + ImGui::GetStyle().ItemSpacing.y * 2;
  const ImVec2 room = ImGui::GetContentRegionAvail();
  const float left = std::floor((room.x - gap) * 0.47f), height = std::max(room.y - guide, ImGui::GetFontSize() * 12);
  ImGui::BeginChild("sensor-view", ImVec2(left, height), ImGuiChildFlags_Borders, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
  const float legend = ImGui::GetTextLineHeightWithSpacing() * 2 + ImGui::GetStyle().ItemSpacing.y;
  View(r, ImVec2(ImGui::GetContentRegionAvail().x, std::max(ImGui::GetContentRegionAvail().y - legend, 80.f)));
  Legend(r);
  ImGui::EndChild();
  ImGui::SameLine();
  ImGui::BeginChild("sensor-data", ImVec2(0, height));
  const float line = ImGui::GetTextLineHeightWithSpacing();
  const float details = Find(r, sensor_) ? line * (6.5f + 1.35f * float(std::clamp<size_t>(r.bases.size(), 1, 6))) : line * 2.5f;
  if (ImGui::BeginTabBar("sensor-tabs")) {
    if (ImGui::BeginTabItem(TR("Sensors"))) {
      SensorTable(r, std::max(ImGui::GetContentRegionAvail().y - details, ImGui::GetTextLineHeightWithSpacing() * 5));
      Details(r);
      ImGui::EndTabItem();
    }
    if (ImGui::BeginTabItem(TR("Base stations"))) {
      BaseTable(r);
      ImGui::EndTabItem();
    }
    ImGui::EndTabBar();
  }
  ImGui::EndChild();
  Guide(r);
}

void SensorPage::Toolbar(viewer::TelemetryClient& client, double now, std::string* selected, const DeviceNamer& name, const Notify& notify) {
  const auto& s = client.Current();
  const auto label = [&](const viewer::Device& d) { return name(d) + "  " + d.serial; };
  std::string shown;
  for (const auto& d : s.devices) if (d.serial == *selected) shown = label(d);
  ImGui::SetNextItemWidth(ImGui::GetFontSize() * 19);
  if (ImGui::BeginCombo("##device", shown.c_str())) {
    for (const auto& d : s.devices) {
      ImGui::BeginDisabled(!d.connected);
      if (ImGui::Selectable(label(d).c_str(), d.serial == *selected)) *selected = d.serial;
      ImGui::EndDisabled();
    }
    ImGui::EndCombo();
  }
  ImGui::SameLine();
  if (ImGui::Button(TR("Start over"))) {
    client.SendCommand(json{{"cmd", "sensors"}, {"serial", *selected}, {"on", true}, {"restart", true}}.dump());
    asked_ = now;
  }
  Hint(TR("Forgets what was counted so far and tests every sensor again"));
  ImGui::SameLine();
  const SensorReport& r = client.Sensors();
  ImGui::BeginDisabled(r.serial != *selected || r.sensors.empty());
  if (ImGui::Button(TR("Save report"))) {
    std::string serial = r.serial;
    std::erase_if(serial, [](char c) { return !std::isalnum(static_cast<unsigned char>(c)) && c != '-' && c != '_'; });
    char stamp[32] = "";
    const std::time_t t = std::time(nullptr);
    if (const std::tm* tm = std::localtime(&t)) std::strftime(stamp, sizeof stamp, "%Y%m%d-%H%M%S", tm);
    const std::string path = lh::platform::PathUtf8(lh::platform::FsPath(lh::BugReportDirectory()) / ("sensors-" + serial + "-" + stamp + ".csv"));
    const std::string error = SaveSensorReport(r, path);
    notify(error.empty() ? lh::i18n::Fmt(TR("Saved %s"), path.c_str()) : error, !error.empty());
  }
  ImGui::EndDisabled();
  Hint(TR("A spreadsheet (CSV) with every sensor and base station, in Documents"));
  ImGui::SameLine();
  ImGui::Checkbox(TR("Turn with the device"), &turnWithDevice_);
  Hint(TR("On: the model turns as you turn the device, and the base stations stay in place. Off: the model stays still, and the light moves around it."));
  ImGui::SameLine();
  ImGui::Checkbox(TR("All light"), &allRays_);
  Hint(TR("Shows the light of every sensor, not only the selected one's"));
  ImGui::SameLine();
  ImGui::Checkbox(TR("Solid"), &solid_);
  Hint(TR("Off: see through the model to the sensors behind it"));
}

ImU32 SensorPage::SensorColor(const SensorReport& r, const SensorReport::Sensor& s) const {
  switch (colors_) {
    case Colors::Lit: return s.litBy ? Ramp(double(s.litBy) / double(std::max<size_t>(r.bases.size(), 1))) : IM_COL32(60, 64, 74, 255);
    case Colors::Rate: return s.total.expected ? Ramp(s.total.Rate()) : IM_COL32(60, 64, 74, 255);
    case Colors::Error: return s.total.error >= 0 ? Ramp(s.total.error / 1e-3) : IM_COL32(60, 64, 74, 255);
    default: return VerdictColor(s.verdict);
  }
}

void SensorPage::View(const SensorReport& r, ImVec2 size) {
  const ImVec2 origin = ImGui::GetCursorScreenPos();
  ImGui::SetNextItemAllowOverlap();
  ImGui::InvisibleButton("view", size, ImGuiButtonFlags_MouseButtonLeft | ImGuiButtonFlags_MouseButtonRight);
  const bool hovered = ImGui::IsItemHovered(), active = ImGui::IsItemActive(), released = ImGui::IsItemDeactivated();
  const ImGuiIO& io = ImGui::GetIO();
  const ImVec2 dragged = ImGui::GetMouseDragDelta(ImGuiMouseButton_Left, 0);
  if (active && ImGui::IsMouseDragging(ImGuiMouseButton_Left)) view_.Orbit(io.MouseDelta.x, io.MouseDelta.y);
  if (hovered && io.MouseWheel != 0) view_.Zoom(io.MouseWheel);
  if (hovered && ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left)) view_.ResetCamera();

  const std::vector<size_t> order = BaseOrder(r);
  DeviceView::Scene scene;
  scene.solid = solid_;
  if (turnWithDevice_ && r.tracking) scene.orientation = r.orientation;
  const double reach = view_.Radius() * 0.8;
  for (const auto& s : r.sensors) {
    const bool selected = s.channel == sensor_;
    scene.markers.push_back({s.position, s.normal, SensorColor(r, s), selected});
    for (const auto& l : s.links) {
      if (!r.bases[size_t(l.base)].placed || l.incidence < 0) continue;
      const bool missing = selected && l.facing && !l.lit;
      if (!missing && !(l.lit && (selected || allRays_))) continue;
      DeviceView::Ray ray;
      ray.to = s.position;
      const double length = reach * (selected ? 1.5 : 0.7);
      for (size_t k = 0; k < 3; ++k) ray.from[k] = s.position[k] + l.direction[k] * length;
      ImVec4 c = ImGui::ColorConvertU32ToFloat4(BaseColor(Slot(order, l.base)));
      if (!selected && sensor_ >= 0) c.w = 0.35f;
      ray.color = ImGui::ColorConvertFloat4ToU32(c);
      ray.expected = missing;
      ray.width = (selected ? 2.5f : 1.3f) * lh::ui::Scale();
      scene.rays.push_back(ray);
    }
  }
  ImDrawList* draw = ImGui::GetWindowDrawList();
  if (!view_.Draw(draw, origin, size, scene)) {
    draw->AddText(origin, lh::ui::kYellow, TR("No OpenGL framebuffer objects: the 3D view can't be drawn"));
    return;
  }

  draw->PushClipRect(origin, ImVec2(origin.x + size.x, origin.y + size.y), true);
  const float fs = ImGui::GetFontSize();
  // The base stations: around the device, in the direction their light comes from
  for (size_t i = 0; i < r.bases.size(); ++i) {
    const auto& b = r.bases[i];
    if (!b.placed) continue;
    DeviceView::Vec3 at, tip;
    for (size_t k = 0; k < 3; ++k) {
      at[k] = view_.Center()[k] + b.direction[k] * view_.Radius() * 1.55;
      tip[k] = view_.Center()[k] + b.direction[k] * view_.Radius() * 1.3;
    }
    ImVec2 p, q;
    if (!view_.Project(at, &p) || !view_.Project(tip, &q)) continue;
    const ImU32 color = BaseColor(Slot(order, int(i)));
    const bool lit = b.sweepsPerSecond > 0;
    draw->AddLine(p, q, color, 2 * lh::ui::Scale());
    const float h = fs * 0.42f;
    if (lit) draw->AddRectFilled(ImVec2(p.x - h, p.y - h), ImVec2(p.x + h, p.y + h), color, h * 0.4f);
    else draw->AddRect(ImVec2(p.x - h, p.y - h), ImVec2(p.x + h, p.y + h), color, h * 0.4f, 0, 2 * lh::ui::Scale());
    const std::string text = BaseLabel(b) + lh::i18n::Fmt("  %.1f m", b.distance);
    const float w = ImGui::CalcTextSize(text.c_str()).x;
    const ImVec2 t(std::clamp(p.x - w / 2, origin.x + 4, std::max(origin.x + 4, origin.x + size.x - w - 4)),
                   std::clamp(p.y - h - fs * 1.2f, origin.y + 12 + ImGui::GetFrameHeight(), origin.y + size.y - fs - 2));  // below the colours' menu
    draw->AddRectFilled(ImVec2(t.x - 3, t.y - 1), ImVec2(t.x + w + 3, t.y + fs + 1), IM_COL32(18, 21, 26, 190), 3);
    draw->AddText(t, IM_COL32(222, 226, 234, 255), text.c_str());
  }
  // The sensors' numbers, and the one under the pointer
  int pointed = -1;
  float best = fs * 1.2f;
  for (const auto& s : r.sensors) {
    ImVec2 p;
    if (!view_.Project(s.position, &p)) continue;
    const bool front = view_.Faces(s.position, s.normal), selected = s.channel == sensor_;
    if (front || selected || !solid_) {
      char text[8];
      std::snprintf(text, sizeof text, "%d", s.channel);
      const ImVec2 t(p.x + fs * 0.55f, p.y - fs * 0.95f);
      draw->AddText(ImVec2(t.x + 1, t.y + 1), IM_COL32(0, 0, 0, 220), text);
      draw->AddText(t, selected ? IM_COL32(255, 255, 255, 255) : IM_COL32(222, 226, 234, front ? 235 : 130), text);
      if (s.verdict == SensorVerdict::Dead) {   // a cross too: not by colour alone
        const float c = fs * 0.3f, w = 2 * lh::ui::Scale();
        draw->AddLine(ImVec2(p.x - c, p.y - c), ImVec2(p.x + c, p.y + c), IM_COL32(255, 255, 255, 255), w);
        draw->AddLine(ImVec2(p.x - c, p.y + c), ImVec2(p.x + c, p.y - c), IM_COL32(255, 255, 255, 255), w);
      }
    }
    const float d = std::hypot(io.MousePos.x - p.x, io.MousePos.y - p.y) + (front ? 0 : fs * 0.5f);
    if (hovered && d < best) { best = d; pointed = s.channel; }
  }
  draw->PopClipRect();
  if (const auto* s = Find(r, pointed); s && !active) {
    if (ImGui::BeginTooltip()) {
      ImGui::Text(TR("Sensor %d"), s->channel);
      ImGui::SameLine();
      ImGui::TextColored(ImGui::ColorConvertU32ToFloat4(VerdictColor(s->verdict)), "%s", VerdictName(s->verdict));
      ImGui::Text(TR("Lit by %d of %d base stations"), s->litBy, int(r.bases.size()));
      ImGui::Text(TR("Hit rate %s"), Percent(s->total.Rate()).c_str());
      ImGui::EndTooltip();
    }
  }
  // A click, not the end of a drag
  if (released && hovered && std::hypot(dragged.x, dragged.y) < fs * 0.3f && ImGui::IsMouseReleased(ImGuiMouseButton_Left)) sensor_ = pointed;

  ImGui::SetCursorScreenPos(ImVec2(origin.x + 6, origin.y + 6));
  ImGui::SetNextItemWidth(fs * 11);
  const char* names[] = {TR("State"), TR("Base stations now"), TR("Hit rate"), TR("Angle error")};
  if (ImGui::BeginCombo("##colors", names[size_t(colors_)])) {
    for (int i = 0; i < 4; ++i) if (ImGui::Selectable(names[i], int(colors_) == i)) colors_ = Colors(i);
    ImGui::EndCombo();
  }
  Hint(TR("What the sensors' colours show"));
  ImGui::SetCursorScreenPos(ImVec2(origin.x, origin.y + size.y + ImGui::GetStyle().ItemSpacing.y));
}

void SensorPage::Legend(const SensorReport& r) const {
  const float gap = ImGui::GetFontSize() * 0.9f;
  if (colors_ == Colors::State) {
    static constexpr SensorVerdict kAll[] = {SensorVerdict::Good, SensorVerdict::Covered, SensorVerdict::Weak, SensorVerdict::Dead, SensorVerdict::Reflection,
                                             SensorVerdict::Inaccurate, SensorVerdict::Untested};
    bool first = true;
    for (const auto v : kAll) {
      const long n = std::count_if(r.sensors.begin(), r.sensors.end(), [&](const auto& s) { return s.verdict == v; });
      if (!n) continue;
      if (!first) ImGui::SameLine(0, gap);
      first = false;
      Swatch(VerdictColor(v));
      ImGui::Text("%s %ld", VerdictName(v), n);
      Hint(VerdictHelp(v));
    }
  } else {
    const std::string high = colors_ == Colors::Lit ? std::to_string(r.bases.size()) : colors_ == Colors::Rate ? "100%" : ">1 mrad";
    ImGui::TextUnformatted("0");
    ImGui::SameLine();
    const ImVec2 p = ImGui::GetCursorScreenPos();
    const float w = ImGui::GetFontSize() * 9, h = ImGui::GetTextLineHeight();
    ImGui::GetWindowDrawList()->AddRectFilledMultiColor(ImVec2(p.x, p.y + h * 0.2f), ImVec2(p.x + w, p.y + h * 0.8f), Ramp(0), Ramp(1), Ramp(1), Ramp(0));
    ImGui::Dummy(ImVec2(w, h));
    ImGui::SameLine();
    ImGui::TextUnformatted(high.c_str());
  }
  const DeviceModel& m = view_.Model();
  if (!m.fromSteamVR) ImGui::TextDisabled("%s", TR("No SteamVR model found: a rough shape from the sensors"));
  else if (m.sensorGap > 0.01) ImGui::TextColored(ImGui::ColorConvertU32ToFloat4(lh::ui::kYellow), TR("SteamVR's model is %.0f mm off the sensors"), m.sensorGap * 1000);
  else ImGui::TextDisabled("%s", TR("Drag: turn   Scroll: zoom   Click: select"));
  if (!m.note.empty()) Hint(m.note.c_str());
}

void SensorPage::SensorTable(const SensorReport& r, float height) {
  constexpr int kColumns = 7;
  if (!ImGui::BeginTable("sensors", kColumns, ImGuiTableFlags_ScrollY | ImGuiTableFlags_RowBg | ImGuiTableFlags_Sortable | ImGuiTableFlags_BordersInnerV |
                                                  ImGuiTableFlags_SizingStretchProp, ImVec2(0, height)))
    return;
  const char* names[] = {"#", TR("State"), TR("Light now"), TR("Hit rate"), TR("Error"), TR("Left out"), TR("Angles")};
  const char* hints[] = {
      TR("The sensor's number in the hardware, as on the model"), nullptr,
      TR("The base stations that hit it within the last second"),
      TR("Of the sweeps it should have seen (facing the base station, sensors around it lit), how many it did"),
      TR("How far its hits are from where the other sensors put it, in milliradians (1 mrad is 1 mm at 1 m)"),
      TR("Hits the tracking left out because they contradicted the other sensors"),
      TR("How many different directions it was tested from. A verdict of no signal needs 4"),
  };
  for (int i = 0; i < kColumns; ++i)
    ImGui::TableSetupColumn(names[i], i == 0 ? ImGuiTableColumnFlags_DefaultSort : ImGuiTableColumnFlags_PreferSortDescending, i == 0 ? 0.6f : i == 1 ? 2.1f : i == 2 ? 1.5f : 1.f);
  ImGui::TableSetupScrollFreeze(0, 1);
  Header(names, hints, kColumns);

  std::vector<const SensorReport::Sensor*> rows;
  for (const auto& s : r.sensors) rows.push_back(&s);
  if (const ImGuiTableSortSpecs* sort = ImGui::TableGetSortSpecs(); sort && sort->SpecsCount) {
    const auto key = [&](const SensorReport::Sensor& s) -> double {
      switch (sort->Specs[0].ColumnIndex) {
        case 1: return s.verdict == SensorVerdict::Good ? 0 : s.verdict == SensorVerdict::Untested ? 1 : s.verdict == SensorVerdict::Dead ? 5 : s.verdict == SensorVerdict::Covered ? 2 : 3;
        case 2: return s.litBy;
        case 3: return s.total.Rate();
        case 4: return s.total.error;
        case 5: return LeftOut(s.total);
        case 6: return s.directions;
        default: return s.channel;
      }
    };
    const bool up = sort->Specs[0].SortDirection != ImGuiSortDirection_Descending;
    std::stable_sort(rows.begin(), rows.end(), [&](const auto* a, const auto* b) { return up ? key(*a) < key(*b) : key(*a) > key(*b); });
  }
  const std::vector<size_t> order = BaseOrder(r);
  for (const auto* s : rows) {
    ImGui::PushID(s->channel);
    ImGui::TableNextRow();
    ImGui::TableNextColumn();
    char text[16];
    std::snprintf(text, sizeof text, "%d", s->channel);
    if (ImGui::Selectable(text, s->channel == sensor_, ImGuiSelectableFlags_SpanAllColumns)) {
      sensor_ = s->channel == sensor_ ? -1 : s->channel;
      // Turned towards the viewer, but not with the device in hand turning too
      if (sensor_ >= 0 && !(turnWithDevice_ && r.tracking && !r.still)) view_.LookAt(s->normal, turnWithDevice_ && r.tracking ? r.orientation : std::array<double, 4>{1, 0, 0, 0});
    }
    ImGui::TableNextColumn();
    Swatch(VerdictColor(s->verdict));
    if (s->verdict == SensorVerdict::Untested && s->progress > 0) ImGui::Text("%s %.0f%%", VerdictName(s->verdict), 100 * s->progress);
    else ImGui::TextUnformatted(VerdictName(s->verdict));
    ImGui::TableNextColumn();
    // A dot per base station, always in the same place
    const ImVec2 p = ImGui::GetCursorScreenPos();
    const float h = ImGui::GetTextLineHeight(), rad = h * 0.28f;
    for (const auto& l : s->links) {
      const size_t slot = Slot(order, l.base);
      const ImVec2 c(p.x + rad + float(slot) * rad * 2.8f, p.y + h / 2);
      if (l.lit) ImGui::GetWindowDrawList()->AddCircleFilled(c, rad, BaseColor(slot));
      else ImGui::GetWindowDrawList()->AddCircle(c, rad * 0.8f, IM_COL32(90, 96, 108, 255));
    }
    ImGui::Dummy(ImVec2(float(r.bases.size()) * rad * 2.8f, h));
    ImGui::SameLine();
    ImGui::Text("%d", s->litBy);
    ImGui::TableNextColumn(); ImGui::TextUnformatted(Percent(s->total.Rate()).c_str());
    ImGui::TableNextColumn(); ImGui::TextUnformatted(Milliradians(s->total.error).c_str());
    ImGui::TableNextColumn(); ImGui::TextUnformatted(Percent(LeftOut(s->total)).c_str());
    ImGui::TableNextColumn(); ImGui::Text("%d", s->directions);
    ImGui::PopID();
  }
  ImGui::EndTable();
}

void SensorPage::Details(const SensorReport& r) {
  const auto* s = Find(r, sensor_);
  if (!s) { ImGui::TextWrapped("%s", TR("Select a sensor, in the list or on the model, to see each base station's light on it.")); return; }
  ImGui::Text(TR("Sensor %d"), s->channel);
  ImGui::SameLine();
  Swatch(VerdictColor(s->verdict));
  ImGui::TextUnformatted(VerdictName(s->verdict));
  ImGui::PushStyleColor(ImGuiCol_Text, lh::ui::kMutedText);
  ImGui::TextWrapped("%s", VerdictHelp(s->verdict));
  ImGui::PopStyleColor();
  const bool widths = std::any_of(r.bases.begin(), r.bases.end(), [](const auto& b) { return !b.lh2; });
  const int columns = widths ? 7 : 6;
  if (!ImGui::BeginTable("links", columns, ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_SizingStretchProp)) return;
  const char* names[] = {TR("Base station"), TR("Light now"), TR("Tilt"), TR("From"), TR("Hit rate"), TR("Error"), TR("Pulse")};
  const char* hints[] = {
      nullptr, TR("Hits per second, or why there are none"),
      TR("The angle the light comes in at: 0 is straight onto the sensor, 90 along the surface. Past 60 it fades, past 72 it isn't used"),
      TR("Where the light comes from, seen from the device: around it (0 front, 90 right, 180 back) and up or down"),
      TR("Of the sweeps it should have seen, how many it did"),
      TR("How far its hits are from where the other sensors put it, in milliradians"),
      TR("Pulse width in microseconds: wider is brighter. Only 1.0 base stations' light has it"),
  };
  for (int i = 0; i < columns; ++i) ImGui::TableSetupColumn(names[i], 0, i == 0 ? 1.7f : i == 1 ? 1.6f : i == 3 ? 1.3f : 1.f);
  Header(names, hints, columns);
  const std::vector<size_t> order = BaseOrder(r);
  for (const size_t index : order) {
    const auto link = std::find_if(s->links.begin(), s->links.end(), [&](const auto& l) { return l.base == int(index); });
    if (link == s->links.end()) continue;
    const auto& l = *link;
    const auto& b = r.bases[index];
    const SensorLight all = Sum(l.planes[0], l.planes[1]);
    ImGui::TableNextRow();
    ImGui::TableNextColumn();
    Swatch(BaseColor(Slot(order, int(index))));
    ImGui::TextUnformatted(BaseLabel(b).c_str());
    if (ImGui::IsItemHovered() && ImGui::BeginTooltip()) {
      ImGui::Text("%s  %s", b.serial.c_str(), b.lh2 ? "2.0" : "1.0");
      if (ImGui::BeginTable("planes", 3, ImGuiTableFlags_SizingFixedFit)) {
        const auto row = [&](const char* what, auto value) {
          ImGui::TableNextRow();
          ImGui::TableNextColumn(); ImGui::TextUnformatted(what);
          for (int k = 0; k < 2; ++k) { ImGui::TableNextColumn(); ImGui::TextUnformatted(value(l.planes[k]).c_str()); }
        };
        const auto count = [](uint32_t SensorLight::*m) { return [m](const SensorLight& x) { return std::to_string(x.*m); }; };
        ImGui::TableNextRow();
        ImGui::TableNextColumn(); ImGui::TextDisabled("%s", TR("Sweep plane"));
        ImGui::TableNextColumn(); ImGui::TextDisabled("1");
        ImGui::TableNextColumn(); ImGui::TextDisabled("2");
        row(TR("Hit rate"), [](const SensorLight& x) { return Percent(x.Rate()); });
        row(TR("Error"), [](const SensorLight& x) { return Milliradians(x.error); });
        row(TR("Hits"), count(&SensorLight::hits));
        row(TR("Used"), count(&SensorLight::used));
        row(TR("Left out: contradicts the others"), count(&SensorLight::outliers));
        row(TR("Left out: comes in too flat"), count(&SensorLight::grazing));
        row(TR("Whole sweep refused"), count(&SensorLight::refused));
        row(TR("Reflected, from behind"), count(&SensorLight::behind));
        ImGui::EndTable();
      }
      ImGui::EndTooltip();
    }
    ImGui::TableNextColumn();
    if (l.lit) ImGui::Text(TR("%.0f hits/s"), l.hitsPerSecond);
    else if (b.sweepsPerSecond <= 0) ImGui::TextDisabled("%s", TR("Device not lit"));
    else if (l.incidence < 0) ImGui::TextDisabled("-");
    else if (l.facing) ImGui::TextColored(ImGui::ColorConvertU32ToFloat4(lh::ui::kYellow), "%s", TR("None, but faces it"));
    else if (l.incidence > 90 * lh::kRadiansPerDegree) ImGui::TextDisabled("%s", TR("Faces away"));
    else if (l.incidence >= 59 * lh::kRadiansPerDegree) ImGui::TextDisabled("%s", TR("Too flat"));
    else ImGui::TextDisabled("%s", TR("Out of its view"));
    ImGui::TableNextColumn();
    if (l.incidence >= 0) ImGui::Text("%.0f°", l.incidence * lh::kDegreesPerRadian);
    else ImGui::TextDisabled("-");
    ImGui::TableNextColumn();
    if (l.incidence >= 0) {
      const auto& d = l.direction;
      double around = std::atan2(d[0], -d[2]) * lh::kDegreesPerRadian;
      if (around < 0) around += 360;
      ImGui::Text("%.0f° %+.0f°", around, std::asin(std::clamp(d[1], -1.0, 1.0)) * lh::kDegreesPerRadian);
    } else ImGui::TextDisabled("-");
    ImGui::TableNextColumn(); ImGui::TextUnformatted(Percent(all.Rate()).c_str());
    ImGui::TableNextColumn(); ImGui::TextUnformatted(Milliradians(all.error).c_str());
    if (widths) {
      ImGui::TableNextColumn();
      if (all.width >= 0) ImGui::Text("%.1f", all.width * 1e6);
      else ImGui::TextDisabled("-");
    }
  }
  ImGui::EndTable();
}

void SensorPage::BaseTable(const SensorReport& r) const {
  if (r.bases.empty()) { ImGui::TextDisabled("%s", TR("No base stations seen")); return; }
  if (!ImGui::BeginTable("bases", 7, ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_SizingStretchProp)) return;
  const char* names[] = {TR("Base station"), TR("Distance"), TR("Sweeps/s"), TR("Sensors"), TR("Hit rate"), TR("Error"), TR("Refused")};
  const char* hints[] = {nullptr, nullptr, TR("Sweeps that lit the device within the last second. About 100 with a clear view of a 2.0 base station"),
                         TR("Sensors lit per sweep, now. Tracking wants 4 or more"), TR("Over every sensor facing it"),
                         TR("Much more than the other base stations': this one was moved, or shakes"),
                         TR("Hits in sweeps refused as a whole: they didn't fit the device's pose")};
  for (int i = 0; i < 7; ++i) ImGui::TableSetupColumn(names[i], 0, i == 0 ? 1.7f : 1.f);
  Header(names, hints, 7);
  const std::vector<size_t> order = BaseOrder(r);
  for (const size_t i : order) {
    const auto& b = r.bases[i];
    ImGui::TableNextRow();
    ImGui::TableNextColumn();
    Swatch(BaseColor(Slot(order, int(i))));
    ImGui::TextUnformatted(BaseLabel(b).c_str());
    Hint(b.serial.c_str());
    ImGui::TableNextColumn();
    if (b.placed) ImGui::Text("%.1f m", b.distance);
    else ImGui::TextDisabled("-");
    ImGui::TableNextColumn(); ImGui::Text("%.0f", b.sweepsPerSecond);
    ImGui::TableNextColumn(); ImGui::Text("%.1f", b.sensorsPerSweep);
    ImGui::TableNextColumn(); ImGui::TextUnformatted(Percent(b.total.Rate()).c_str());
    ImGui::TableNextColumn(); ImGui::TextUnformatted(Milliradians(b.total.error).c_str());
    ImGui::TableNextColumn(); ImGui::TextUnformatted(b.total.hits ? Percent(double(b.total.refused) / b.total.hits).c_str() : "-");
  }
  ImGui::EndTable();
  ImGui::Spacing();
  if (r.typicalRate >= 0)
    ImGui::TextWrapped(TR("A typical sensor of this device sees %s of the light it should. Low on every sensor and base station: look at the wireless link or shiny surfaces first, not at the sensors."),
                       Percent(r.typicalRate).c_str());
}

void SensorPage::Guide(const SensorReport& r) const {
  double done = 0;
  std::string left;
  int untested = 0;
  for (const auto& s : r.sensors) {
    done += s.progress;
    if (s.verdict != SensorVerdict::Untested) continue;
    if (++untested <= 8) left += (left.empty() ? "" : ", ") + std::to_string(s.channel);
  }
  if (untested > 8) left += "...";
  const float share = float(done / double(std::max<size_t>(r.sensors.size(), 1)));
  const std::string bar = lh::i18n::Fmt(TR("%d of %d sensors tested"), int(r.sensors.size()) - untested, int(r.sensors.size()));
  ImGui::PushStyleColor(ImGuiCol_PlotHistogram, untested ? IM_COL32(46, 92, 168, 255) : IM_COL32(38, 118, 62, 255));
  ImGui::ProgressBar(share, ImVec2(-1, ImGui::GetFrameHeight() * 1.1f), bar.c_str());
  ImGui::PopStyleColor();
  if (!r.tracking) ImGui::TextColored(ImGui::ColorConvertU32ToFloat4(lh::ui::kYellow), "%s", TR("Not tracked now: hold the device where base stations can see it"));
  else if (!untested) ImGui::TextUnformatted(TR("Every sensor is tested"));
  else ImGui::Text(TR("Take the device off and turn it slowly every way, covering as little of it as you can. Left: %s"), left.c_str());
}

}  // namespace openhouse::overlay
