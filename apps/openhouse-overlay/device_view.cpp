#include "device_view.hpp"

#include <GLFW/glfw3.h>

#include <algorithm>
#include <cmath>
#include <numbers>

namespace openhouse::overlay {
namespace {
using Vec3 = DeviceView::Vec3;

// Not in the OpenGL 1.1 headers Windows has: OpenGL 3.0 / ARB_framebuffer_object, loaded at run time.
#ifndef APIENTRY
#define APIENTRY
#endif
constexpr GLenum kFramebuffer = 0x8D40, kRenderbuffer = 0x8D41, kColorAttachment = 0x8CE0, kDepthAttachment = 0x8D00,
                 kComplete = 0x8CD5, kDepth24 = 0x81A6, kFramebufferBinding = 0x8CA6, kClampToEdge = 0x812F;
struct Functions {
  void(APIENTRY* genFramebuffers)(GLsizei, GLuint*) = nullptr;
  void(APIENTRY* bindFramebuffer)(GLenum, GLuint) = nullptr;
  void(APIENTRY* framebufferTexture2D)(GLenum, GLenum, GLenum, GLuint, GLint) = nullptr;
  GLenum(APIENTRY* checkFramebufferStatus)(GLenum) = nullptr;
  void(APIENTRY* genRenderbuffers)(GLsizei, GLuint*) = nullptr;
  void(APIENTRY* bindRenderbuffer)(GLenum, GLuint) = nullptr;
  void(APIENTRY* renderbufferStorage)(GLenum, GLenum, GLsizei, GLsizei) = nullptr;
  void(APIENTRY* framebufferRenderbuffer)(GLenum, GLenum, GLenum, GLuint) = nullptr;
  bool ok = false;
  Functions() {
    const auto load = [](auto& f, const char* name) {
      f = reinterpret_cast<std::remove_reference_t<decltype(f)>>(glfwGetProcAddress(name));
      return f != nullptr;
    };
    ok = load(genFramebuffers, "glGenFramebuffers") && load(bindFramebuffer, "glBindFramebuffer") &&
         load(framebufferTexture2D, "glFramebufferTexture2D") && load(checkFramebufferStatus, "glCheckFramebufferStatus") &&
         load(genRenderbuffers, "glGenRenderbuffers") && load(bindRenderbuffer, "glBindRenderbuffer") &&
         load(renderbufferStorage, "glRenderbufferStorage") && load(framebufferRenderbuffer, "glFramebufferRenderbuffer");
  }
};
const Functions& Gl() {
  static const Functions f;
  return f;
}

constexpr double kFocal = 2.6;     // 1 / tan(half the field of view): ~42 degrees
constexpr double kShell = 0.015;  // m: how deep under the model's surface a sensor may be and still count as on it
constexpr double kBack = 4.4;      // the camera's distance, in radii of the device
constexpr float kSupersample = 2;  // drawn at twice the size: smooth edges

Vec3 Sub(const Vec3& a, const Vec3& b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
Vec3 Cross(const Vec3& a, const Vec3& b) { return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]}; }
double Dot(const Vec3& a, const Vec3& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
double Length(const Vec3& a) { return std::sqrt(Dot(a, a)); }
Vec3 Mul(const std::array<double, 9>& m, const Vec3& v) {
  return {m[0] * v[0] + m[1] * v[1] + m[2] * v[2], m[3] * v[0] + m[4] * v[1] + m[5] * v[2], m[6] * v[0] + m[7] * v[1] + m[8] * v[2]};
}
std::array<double, 9> Mul(const std::array<double, 9>& a, const std::array<double, 9>& b) {
  std::array<double, 9> o{};
  for (size_t r = 0; r < 3; ++r)
    for (size_t c = 0; c < 3; ++c)
      for (size_t k = 0; k < 3; ++k) o[r * 3 + c] += a[r * 3 + k] * b[k * 3 + c];
  return o;
}
std::array<double, 9> Matrix(const std::array<double, 4>& q) {
  const double n = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
  if (!(n > 1e-9)) return {1, 0, 0, 0, 1, 0, 0, 0, 1};
  const double w = q[0] / n, x = q[1] / n, y = q[2] / n, z = q[3] / n;
  return {1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w), 2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w),
          2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)};
}
std::array<double, 9> Camera(double yaw, double pitch) {
  const double cy = std::cos(yaw), sy = std::sin(yaw), cp = std::cos(pitch), sp = std::sin(pitch);
  return Mul({1, 0, 0, 0, cp, -sp, 0, sp, cp}, {cy, 0, -sy, 0, 1, 0, sy, 0, cy});
}
void Color(ImU32 c, float alpha = 1) {
  const ImVec4 v = ImGui::ColorConvertU32ToFloat4(c);
  glColor4f(v.x, v.y, v.z, v.w * alpha);
}
void Vertex(const Vec3& p) { glVertex3d(p[0], p[1], p[2]); }
}  // namespace

void DeviceView::SetModel(DeviceModel model) {
  model_ = std::move(model);
  listDirty_ = true;
  Vec3 lo{1e9, 1e9, 1e9}, hi{-1e9, -1e9, -1e9};
  for (const auto& v : model_.triangles)
    for (size_t k = 0; k < 3; ++k) { lo[k] = std::min(lo[k], double(v.p[k])); hi[k] = std::max(hi[k], double(v.p[k])); }
  if (model_.triangles.empty()) { center_ = {}; radius_ = 0.06; return; }
  center_ = {(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, (lo[2] + hi[2]) / 2};
  radius_ = std::clamp(Length(Sub(hi, lo)) / 2, 0.02, 1.0);
}

void DeviceView::Orbit(float dx, float dy) {
  yaw_ -= dx * 0.008;
  pitch_ = std::clamp(pitch_ + dy * 0.008, -1.55, 1.55);
}
void DeviceView::Zoom(float steps) { zoom_ = std::clamp(zoom_ * std::pow(0.88, steps), 0.35, 3.0); }
void DeviceView::ResetCamera() { yaw_ = 0.6; pitch_ = 0.5; zoom_ = 1; }

void DeviceView::LookAt(const Vec3& direction, const std::array<double, 4>& orientation) {
  const Vec3 d = Mul(Matrix(orientation), direction);
  if (Length(d) < 1e-6) return;
  yaw_ = std::atan2(d[0], d[2]);
  pitch_ = std::clamp(std::asin(std::clamp(d[1] / Length(d), -1.0, 1.0)), -1.55, 1.55);
}

DeviceView::Vec3 DeviceView::ToCamera(const Vec3& p) const {
  Vec3 c = Mul(turn_, Sub(p, center_));
  c[2] -= kBack * radius_ * zoom_;
  return c;
}

bool DeviceView::Project(const Vec3& p, ImVec2* out) const {
  const Vec3 c = ToCamera(p);
  if (c[2] > -1e-3) return false;
  const double half = std::min(size_.x, size_.y) / 2;
  *out = ImVec2(float(origin_.x + size_.x / 2 + half * kFocal * c[0] / -c[2]), float(origin_.y + size_.y / 2 - half * kFocal * c[1] / -c[2]));
  return true;
}

bool DeviceView::Faces(const Vec3& p, const Vec3& normal) const {
  const Vec3 c = ToCamera(p), n = Mul(turn_, normal);
  return Dot(c, n) < 0;
}

bool DeviceView::Resize(int w, int h) {
  if (failed_ || !Gl().ok) return false;
  if (w == width_ && h == height_) return true;
  if (!framebuffer_) {
    Gl().genFramebuffers(1, &framebuffer_);
    Gl().genRenderbuffers(1, &depth_);
    glGenTextures(1, &texture_);
  }
  GLint before = 0;
  glGetIntegerv(kFramebufferBinding, &before);
  glBindTexture(GL_TEXTURE_2D, texture_);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, kClampToEdge);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, kClampToEdge);
  glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
  glBindTexture(GL_TEXTURE_2D, 0);
  Gl().bindRenderbuffer(kRenderbuffer, depth_);
  Gl().renderbufferStorage(kRenderbuffer, kDepth24, w, h);
  Gl().bindRenderbuffer(kRenderbuffer, 0);
  Gl().bindFramebuffer(kFramebuffer, framebuffer_);
  Gl().framebufferTexture2D(kFramebuffer, kColorAttachment, GL_TEXTURE_2D, texture_, 0);
  Gl().framebufferRenderbuffer(kFramebuffer, kDepthAttachment, kRenderbuffer, depth_);
  failed_ = Gl().checkFramebufferStatus(kFramebuffer) != kComplete;
  Gl().bindFramebuffer(kFramebuffer, GLuint(before));
  width_ = w;
  height_ = h;
  return !failed_;
}

// A disc on the surface, facing along the sensor's normal; the selected one with a white ring.
void DeviceView::DrawMarkers(const Scene& scene, float alpha, bool facing) const {
  constexpr int kSides = 20;
  for (const auto& m : scene.markers) {
    if (facing && !Faces(m.position, m.normal)) continue;
    const Vec3 n = m.normal;
    Vec3 u = Cross(n, std::abs(n[1]) < 0.9 ? Vec3{0, 1, 0} : Vec3{1, 0, 0});
    const double un = std::max(Length(u), 1e-9);
    u = {u[0] / un, u[1] / un, u[2] / un};
    const Vec3 v = Cross(n, u);
    const auto disc = [&](double r, double lift, ImU32 color) {
      Color(color, alpha);
      glBegin(GL_TRIANGLE_FAN);
      const auto at = [&](double a, double b) {
        Vec3 p;
        for (size_t k = 0; k < 3; ++k) p[k] = m.position[k] + n[k] * lift + u[k] * a + v[k] * b;
        Vertex(p);
      };
      at(0, 0);
      for (int i = 0; i <= kSides; ++i) at(r * std::cos(2 * std::numbers::pi * i / kSides), r * std::sin(2 * std::numbers::pi * i / kSides));
      glEnd();
    };
    const double r = std::clamp(radius_ * 0.06, 0.0025, 0.006);
    disc(r * (m.selected ? 1.75 : 1.3), r * 0.3, m.selected ? IM_COL32(255, 255, 255, 255) : IM_COL32(12, 14, 18, 255));
    disc(r, r * 0.45, m.color);
  }
}

bool DeviceView::Draw(ImDrawList* draw, ImVec2 origin, ImVec2 size, const Scene& scene) {
  origin_ = origin;
  size_ = size;
  turn_ = Mul(Camera(yaw_, pitch_), Matrix(scene.orientation));
  const int w = std::clamp(int(size.x * kSupersample), 16, 4096), h = std::clamp(int(size.y * kSupersample), 16, 4096);
  if (!Resize(w, h)) return false;

  GLint before = 0;
  glGetIntegerv(kFramebufferBinding, &before);
  glPushAttrib(GL_ALL_ATTRIB_BITS);
  glMatrixMode(GL_PROJECTION); glPushMatrix(); glLoadIdentity();
  const double back = kBack * radius_ * zoom_, zNear = std::max(back - 3 * radius_, radius_ * 0.05), zFar = back + 4 * radius_;
  // The shorter side has the field of view, as in Project().
  const double half = std::min(w, h), fx = zNear / kFocal * w / half, fy = zNear / kFocal * h / half;
  glFrustum(-fx, fx, -fy, fy, zNear, zFar);
  glMatrixMode(GL_MODELVIEW); glPushMatrix(); glLoadIdentity();

  Gl().bindFramebuffer(kFramebuffer, framebuffer_);
  glViewport(0, 0, w, h);
  glDisable(GL_SCISSOR_TEST);
  glDisable(GL_TEXTURE_2D);
  glDisable(GL_CULL_FACE);
  glDisable(GL_ALPHA_TEST);
  glDepthMask(GL_TRUE);
  glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
  glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
  glClearColor(0.071f, 0.082f, 0.102f, 1);
  glClearDepth(1);
  glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
  glEnable(GL_DEPTH_TEST);
  glDepthFunc(GL_LEQUAL);
  glEnable(GL_BLEND);
  glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

  // A light over the viewer's shoulder, fixed to the camera
  const GLfloat light[4] = {0.35f, 0.6f, 1, 0}, ambient[4] = {0.35f, 0.35f, 0.38f, 1}, diffuse[4] = {0.75f, 0.75f, 0.75f, 1}, none[4] = {0, 0, 0, 1};
  glLightfv(GL_LIGHT0, GL_POSITION, light);
  glLightfv(GL_LIGHT0, GL_AMBIENT, none);
  glLightfv(GL_LIGHT0, GL_DIFFUSE, diffuse);
  glLightfv(GL_LIGHT0, GL_SPECULAR, none);
  glLightModelfv(GL_LIGHT_MODEL_AMBIENT, ambient);
  glLightModeli(GL_LIGHT_MODEL_TWO_SIDE, GL_TRUE);

  const auto& t = turn_;
  const GLdouble view[16] = {t[0], t[3], t[6], 0, t[1], t[4], t[7], 0, t[2], t[5], t[8], 0, 0, 0, -back, 1};
  glMultMatrixd(view);
  glTranslated(-center_[0], -center_[1], -center_[2]);

  if (listDirty_) {
    listDirty_ = false;
    if (!list_) list_ = glGenLists(1);
    glNewList(list_, GL_COMPILE);
    glBegin(GL_TRIANGLES);
    for (const auto& v : model_.triangles) { glNormal3fv(v.n.data()); glVertex3fv(v.p.data()); }
    glEnd();
    glEndList();
  }
  glEnable(GL_LIGHTING);
  glEnable(GL_LIGHT0);
  glDisable(GL_LIGHT1);
  glEnable(GL_NORMALIZE);
  glEnable(GL_COLOR_MATERIAL);
  glColorMaterial(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE);
  // A little back, so the sensors on its surface aren't cut into by it
  glEnable(GL_POLYGON_OFFSET_FILL);
  glPolygonOffset(1.5f, 4);
  if (!scene.solid) glDepthMask(GL_FALSE);
  glColor4f(0.46f, 0.49f, 0.55f, scene.solid ? 1.f : 0.22f);
  glCallList(list_);
  glDepthMask(GL_TRUE);
  glDisable(GL_POLYGON_OFFSET_FILL);
  glDisable(GL_LIGHTING);

  // Sensors behind the model, faint through it, then the ones in sight
  glDepthMask(GL_FALSE);
  glDepthFunc(GL_GREATER);
  DrawMarkers(scene, 0.30f);
  glDepthMask(GL_TRUE);
  glDepthFunc(GL_LEQUAL);
  DrawMarkers(scene, 1);
  // The sensors sit under the shell, up to several mm: the ones facing the viewer count as in sight through that much.
  GLdouble projection[16];
  glGetDoublev(GL_PROJECTION_MATRIX, projection);
  projection[10] += kShell * 2 * zFar * zNear / ((zFar - zNear) * back * back);
  glMatrixMode(GL_PROJECTION);
  glLoadMatrixd(projection);
  glMatrixMode(GL_MODELVIEW);
  DrawMarkers(scene, 1, true);

  glEnable(GL_LINE_SMOOTH);
  glLineStipple(int(2 * kSupersample), 0x5555);
  for (const auto& ray : scene.rays) {
    glLineWidth(ray.width * kSupersample);
    if (ray.expected) glEnable(GL_LINE_STIPPLE);
    glBegin(GL_LINES);
    Color(ray.color, 0.35f); Vertex(ray.from);
    Color(ray.color, 1); Vertex(ray.to);
    glEnd();
    glDisable(GL_LINE_STIPPLE);
  }

  Gl().bindFramebuffer(kFramebuffer, GLuint(before));
  glMatrixMode(GL_PROJECTION); glPopMatrix();
  glMatrixMode(GL_MODELVIEW); glPopMatrix();
  glPopAttrib();
  // GL's rows are bottom-up
  draw->AddImage(static_cast<ImTextureID>(texture_), origin, ImVec2(origin.x + size.x, origin.y + size.y), ImVec2(0, 1), ImVec2(1, 0));
  return true;
}

}  // namespace openhouse::overlay
