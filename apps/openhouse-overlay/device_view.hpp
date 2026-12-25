// The Sensor check page's 3D view: a device model with its light sensors and the light reaching them, drawn
// with OpenGL into a texture (it needs a depth buffer, which the ImGui draw lists don't have).
#pragma once

#include <array>
#include <cstdint>
#include <vector>

#include <imgui.h>

#include "device_model.hpp"

namespace openhouse::overlay {

class DeviceView {
 public:
  using Vec3 = std::array<double, 3>;
  struct Marker {        // a sensor
    Vec3 position{}, normal{};
    ImU32 color = 0;
    bool selected = false;
  };
  struct Ray {           // light reaching a sensor, from outside inwards
    Vec3 from{}, to{};
    ImU32 color = 0;
    bool expected = false;  // dashed: should be there, isn't
    float width = 1;
  };
  struct Scene {
    std::vector<Marker> markers;
    std::vector<Ray> rays;
    std::array<double, 4> orientation{1, 0, 0, 0};  // the device's turn in the view, w x y z
    bool solid = true;
  };

  DeviceView() = default;
  DeviceView(const DeviceView&) = delete;
  DeviceView& operator=(const DeviceView&) = delete;

  void SetModel(DeviceModel model);
  const DeviceModel& Model() const { return model_; }
  double Radius() const { return radius_; }
  const Vec3& Center() const { return center_; }

  void Orbit(float dx, float dy);
  void Zoom(float steps);
  void ResetCamera();
  // Turns the camera to look at a direction of the device (its head frame) face on.
  void LookAt(const Vec3& direction, const std::array<double, 4>& orientation);

  // Draws the scene into the rectangle of the current window. False without framebuffer objects.
  bool Draw(ImDrawList* draw, ImVec2 origin, ImVec2 size, const Scene& scene);
  // A point of the device (its head frame) on screen, as last drawn; false behind the camera.
  bool Project(const Vec3& p, ImVec2* out) const;
  // Whether a face with this normal at p is turned to the camera, as last drawn.
  bool Faces(const Vec3& p, const Vec3& normal) const;

 private:
  bool Resize(int w, int h);
  void DrawMarkers(const Scene& scene, float alpha, bool facing = false) const;  // facing: only the ones facing the viewer
  Vec3 ToCamera(const Vec3& p) const;

  DeviceModel model_;
  Vec3 center_{};
  double radius_ = 0.06;
  double yaw_ = 0.6, pitch_ = 0.5, zoom_ = 1;
  std::array<double, 9> turn_{1, 0, 0, 0, 1, 0, 0, 0, 1};  // camera from device, rows
  ImVec2 origin_{}, size_{1, 1};
  unsigned framebuffer_ = 0, texture_ = 0, depth_ = 0, list_ = 0;
  int width_ = 0, height_ = 0;
  bool listDirty_ = true, failed_ = false;
};

}  // namespace openhouse::overlay
