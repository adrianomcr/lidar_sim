#include "scene_view.h"

#include <algorithm>
#include <cmath>
#include <cstring>

#include <Eigen/Geometry>

#include <QKeyEvent>
#include <QMouseEvent>
#include <QWheelEvent>

namespace lidar_sim {
namespace {

const char* kVertexShader = R"(#version 330 core
layout(location = 0) in vec3 position;
layout(location = 1) in vec3 normal;
layout(location = 2) in vec3 color;
layout(location = 3) in vec2 uv;
uniform mat4 mvp;
uniform float point_size;
uniform float depth_bias;
out vec3 v_normal;
out vec3 v_color;
out vec2 v_uv;
void main() {
  gl_Position = mvp * vec4(position, 1.0);
  gl_Position.z -= depth_bias * gl_Position.w;
  v_normal = normal;
  v_color = color;
  v_uv = uv;
  gl_PointSize = point_size;
}
)";

const char* kFragmentShader = R"(#version 330 core
in vec3 v_normal;
in vec3 v_color;
in vec2 v_uv;
uniform int lighting;
uniform float alpha;
uniform int use_texture;
uniform sampler2D albedo;
out vec4 frag_color;
void main() {
  vec3 color = use_texture == 1 ? texture(albedo, v_uv).rgb : v_color;
  if (lighting == 1) {
    vec3 light = normalize(vec3(0.30, 0.45, 0.84));
    float shade = 0.38 + 0.62 * abs(dot(normalize(v_normal), light));
    color *= shade;
  }
  frag_color = vec4(color, alpha);
}
)";

QPoint eventPosition(QMouseEvent* event) {
#if QT_VERSION >= QT_VERSION_CHECK(6, 0, 0)
  return event->position().toPoint();
#else
  return event->pos();
#endif
}

Eigen::Matrix4f perspective(float fov_y_deg, float aspect, float near_z, float far_z) {
  const float f = 1.0f / std::tan(fov_y_deg * static_cast<float>(M_PI) / 360.0f);
  Eigen::Matrix4f matrix = Eigen::Matrix4f::Zero();
  matrix(0, 0) = f / aspect;
  matrix(1, 1) = f;
  matrix(2, 2) = (far_z + near_z) / (near_z - far_z);
  matrix(3, 2) = -1.0f;
  matrix(2, 3) = (2.0f * far_z * near_z) / (near_z - far_z);
  return matrix;
}

Eigen::Matrix4f lookAt(const Eigen::Vector3f& eye, const Eigen::Vector3f& center,
                       const Eigen::Vector3f& up) {
  const Eigen::Vector3f forward = (center - eye).normalized();
  const Eigen::Vector3f side = forward.cross(up).normalized();
  const Eigen::Vector3f camera_up = side.cross(forward);
  Eigen::Matrix4f matrix = Eigen::Matrix4f::Identity();
  matrix(0, 0) = side.x();
  matrix(0, 1) = side.y();
  matrix(0, 2) = side.z();
  matrix(0, 3) = -side.dot(eye);
  matrix(1, 0) = camera_up.x();
  matrix(1, 1) = camera_up.y();
  matrix(1, 2) = camera_up.z();
  matrix(1, 3) = -camera_up.dot(eye);
  matrix(2, 0) = -forward.x();
  matrix(2, 1) = -forward.y();
  matrix(2, 2) = -forward.z();
  matrix(2, 3) = forward.dot(eye);
  return matrix;
}

}  // namespace

SceneView::SceneView(QWidget* parent) : QOpenGLWidget(parent) {
  setFocusPolicy(Qt::StrongFocus);
  setMinimumSize(320, 240);
  setToolTip(
      "Left drag orbits, right drag pans, wheel zooms. Hold Shift and drag a frame axis to move "
      "it, or the ring to yaw. Shift-click a waypoint to select it. F frames the scene, Space plays.");
}

SceneView::~SceneView() {
  if (!functions_ready_ || context() == nullptr) {
    return;
  }
  makeCurrent();
  for (Buffer* buffer : {&opaque_, &planes_, &points_, &sensor_, &path_, &gizmo_}) {
    glDeleteBuffers(1, &buffer->vbo);
    if (buffer->indexed) {
      glDeleteBuffers(1, &buffer->ebo);
    }
    glDeleteVertexArrays(1, &buffer->vao);
  }
  destroyTextured();
  if (dummy_texture_ != 0) {
    glDeleteTextures(1, &dummy_texture_);
    dummy_texture_ = 0;
  }
  doneCurrent();
}

void SceneView::setScene(SceneMesh mesh) {
  opaque_vertices_ = std::move(mesh.opaque_vertices);
  opaque_indices_ = std::move(mesh.opaque_indices);
  plane_vertices_ = std::move(mesh.plane_vertices);
  plane_indices_ = std::move(mesh.plane_indices);
  textured_cpu_ = std::move(mesh.textured);
  opaque_dirty_ = true;
  planes_dirty_ = true;
  textured_dirty_ = true;
  frameScene(mesh.bounds_min, mesh.bounds_max);
}

void SceneView::setPoints(std::vector<float> points) {
  point_vertices_ = std::move(points);
  points_dirty_ = true;
  update();
}

void SceneView::setSensorLines(std::vector<float> lines) {
  sensor_lines_ = std::move(lines);
  sensor_dirty_ = true;
  update();
}

void SceneView::setPathLines(std::vector<float> lines) {
  path_lines_ = std::move(lines);
  path_dirty_ = true;
  update();
}

void SceneView::frameScene(const Eigen::Vector3d& min_corner, const Eigen::Vector3d& max_corner) {
  framed_min_ = min_corner;
  framed_max_ = max_corner;
  has_frame_ = true;
  const Eigen::Vector3d center = 0.5 * (min_corner + max_corner);
  target_ = center.cast<float>();
  scene_radius_ = std::max(1.0f, static_cast<float>(0.5 * (max_corner - min_corner).norm()));
  distance_ = scene_radius_ * 1.65f;
  yaw_deg_ = 38.0f;
  pitch_deg_ = 26.0f;
  update();
}

void SceneView::setShowWorld(bool enabled) {
  show_world_ = enabled;
  update();
}

void SceneView::setShowPoints(bool enabled) {
  show_points_ = enabled;
  update();
}

void SceneView::setShowSensor(bool enabled) {
  show_sensor_ = enabled;
  update();
}

void SceneView::setShowPath(bool enabled) {
  show_path_ = enabled;
  update();
}

void SceneView::setWireframe(bool enabled) {
  wireframe_ = enabled;
  update();
}

void SceneView::setPointSize(float pixels) {
  point_size_ = std::max(1.0f, pixels);
  update();
}

void SceneView::initializeGL() {
  initializeOpenGLFunctions();
  functions_ready_ = true;
  glEnable(GL_DEPTH_TEST);
  glEnable(GL_PROGRAM_POINT_SIZE);
  polygon_mode_ =
      reinterpret_cast<void (*)(GLenum, GLenum)>(context()->getProcAddress("glPolygonMode"));

  if (!program_.addShaderFromSourceCode(QOpenGLShader::Vertex, kVertexShader) ||
      !program_.addShaderFromSourceCode(QOpenGLShader::Fragment, kFragmentShader) ||
      !program_.link()) {
    shader_error_ = program_.log();
    return;
  }
  mvp_location_ = program_.uniformLocation("mvp");
  point_size_location_ = program_.uniformLocation("point_size");
  depth_bias_location_ = program_.uniformLocation("depth_bias");
  lighting_location_ = program_.uniformLocation("lighting");
  alpha_location_ = program_.uniformLocation("alpha");
  use_texture_location_ = program_.uniformLocation("use_texture");
  albedo_location_ = program_.uniformLocation("albedo");
  program_.bind();
  glUniform1i(albedo_location_, 0);
  program_.release();

  const unsigned char white[3] = {255, 255, 255};
  glGenTextures(1, &dummy_texture_);
  glBindTexture(GL_TEXTURE_2D, dummy_texture_);
  glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB, 1, 1, 0, GL_RGB, GL_UNSIGNED_BYTE, white);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);

  createBuffer(opaque_, true);
  createBuffer(planes_, true);
  createBuffer(points_, false);
  createBuffer(sensor_, false);
  createBuffer(path_, false);
  createBuffer(gizmo_, false);
  gl_ready_ = true;
}

void SceneView::setWaypointMarkers(std::vector<WaypointMarker> markers, int selected) {
  waypoints_ = std::move(markers);
  selected_waypoint_ = selected;
  if (selected_waypoint_ < 0 || selected_waypoint_ >= static_cast<int>(waypoints_.size())) {
    selected_waypoint_ = -1;
  }
  if (grab_ != Grab::None &&
      (grab_index_ < 0 || grab_index_ >= static_cast<int>(waypoints_.size()))) {
    grab_ = Grab::None;
  }
  rebuildGizmos();
  update();
}

void SceneView::setWaypointHandlers(
    std::function<void(int index)> on_select,
    std::function<void(int index, const Eigen::Vector3d& position, double yaw)> on_pose) {
  on_waypoint_select_ = std::move(on_select);
  on_waypoint_pose_ = std::move(on_pose);
}

void SceneView::resizeGL(int width, int height) {
  viewport_width_ = std::max(width, 1);
  viewport_height_ = std::max(height, 1);
}

void SceneView::createBuffer(Buffer& buffer, bool indexed) {
  buffer.indexed = indexed;
  glGenVertexArrays(1, &buffer.vao);
  glGenBuffers(1, &buffer.vbo);
  glBindVertexArray(buffer.vao);
  glBindBuffer(GL_ARRAY_BUFFER, buffer.vbo);
  const int stride = 9 * static_cast<int>(sizeof(float));
  glEnableVertexAttribArray(0);
  glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, stride, nullptr);
  glEnableVertexAttribArray(1);
  glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, stride,
                        reinterpret_cast<void*>(3 * sizeof(float)));
  glEnableVertexAttribArray(2);
  glVertexAttribPointer(2, 3, GL_FLOAT, GL_FALSE, stride,
                        reinterpret_cast<void*>(6 * sizeof(float)));
  if (indexed) {
    glGenBuffers(1, &buffer.ebo);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, buffer.ebo);
  }
  glBindVertexArray(0);
}

void SceneView::createTexturedBuffer(Buffer& buffer) {
  buffer.indexed = true;
  glGenVertexArrays(1, &buffer.vao);
  glGenBuffers(1, &buffer.vbo);
  glGenBuffers(1, &buffer.ebo);
  glBindVertexArray(buffer.vao);
  glBindBuffer(GL_ARRAY_BUFFER, buffer.vbo);
  const int stride = 8 * static_cast<int>(sizeof(float));
  glEnableVertexAttribArray(0);
  glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, stride, nullptr);
  glEnableVertexAttribArray(1);
  glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, stride, reinterpret_cast<void*>(3 * sizeof(float)));
  glEnableVertexAttribArray(3);
  glVertexAttribPointer(3, 2, GL_FLOAT, GL_FALSE, stride, reinterpret_cast<void*>(6 * sizeof(float)));
  glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, buffer.ebo);
  glBindVertexArray(0);
}

void SceneView::destroyTextured() {
  for (TexturedGpu& part : textured_gpu_) {
    if (part.texture != 0) {
      glDeleteTextures(1, &part.texture);
    }
    glDeleteBuffers(1, &part.geometry.vbo);
    glDeleteBuffers(1, &part.geometry.ebo);
    glDeleteVertexArrays(1, &part.geometry.vao);
  }
  textured_gpu_.clear();
}

void SceneView::uploadTextured() {
  destroyTextured();
  textured_gpu_.reserve(textured_cpu_.size());
  for (const TexturedSurface& surface : textured_cpu_) {
    if (surface.width <= 0 || surface.height <= 0 || surface.indices.empty()) {
      continue;
    }
    const auto bytes = static_cast<std::size_t>(surface.width) * static_cast<std::size_t>(surface.height) * 3;
    if (surface.rgb.size() != bytes) {
      continue;
    }
    TexturedGpu part;
    createTexturedBuffer(part.geometry);
    upload(part.geometry, surface.vertices, &surface.indices);

    std::vector<unsigned char> upright(surface.rgb.size());
    const int stride = surface.width * 3;
    for (int row = 0; row < surface.height; ++row) {
      std::memcpy(upright.data() + static_cast<std::size_t>(surface.height - 1 - row) * static_cast<std::size_t>(stride),
                  surface.rgb.data() + static_cast<std::size_t>(row) * static_cast<std::size_t>(stride),
                  static_cast<std::size_t>(stride));
    }
    glGenTextures(1, &part.texture);
    glBindTexture(GL_TEXTURE_2D, part.texture);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB, surface.width, surface.height, 0, GL_RGB, GL_UNSIGNED_BYTE,
                 upright.data());
    glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
    textured_gpu_.push_back(part);
  }
  glBindTexture(GL_TEXTURE_2D, dummy_texture_);
}

void SceneView::upload(Buffer& buffer, const std::vector<float>& vertices,
                       const std::vector<unsigned int>* indices) {
  glBindBuffer(GL_ARRAY_BUFFER, buffer.vbo);
  glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(vertices.size() * sizeof(float)),
               vertices.empty() ? nullptr : vertices.data(), GL_DYNAMIC_DRAW);
  if (indices != nullptr) {
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, buffer.ebo);
    glBufferData(GL_ELEMENT_ARRAY_BUFFER,
                 static_cast<GLsizeiptr>(indices->size() * sizeof(unsigned int)),
                 indices->empty() ? nullptr : indices->data(), GL_DYNAMIC_DRAW);
    buffer.count = static_cast<int>(indices->size());
  } else {
    buffer.count = static_cast<int>(vertices.size() / 9);
  }
}

void SceneView::draw(const Buffer& buffer, GLenum mode) {
  if (buffer.count <= 0) {
    return;
  }
  glBindVertexArray(buffer.vao);
  if (buffer.indexed) {
    glDrawElements(mode, buffer.count, GL_UNSIGNED_INT, nullptr);
  } else {
    glDrawArrays(mode, 0, buffer.count);
  }
}

Eigen::Matrix4f SceneView::mvpMatrix() const {
  const float aspect =
      static_cast<float>(viewport_width_) / static_cast<float>(std::max(viewport_height_, 1));
  const float near_z = std::max(0.05f, distance_ * 0.0015f);
  const float far_z = distance_ + scene_radius_ * 8.0f + 20.0f;
  return perspective(45.0f, aspect, near_z, far_z) * viewMatrix();
}

Eigen::Vector3d SceneView::yawRingCenter(const Eigen::Vector3d& origin) const {
  float pixels_per_meter = 0.0f;
  for (const Eigen::Vector3d& axis :
       {Eigen::Vector3d::UnitX(), Eigen::Vector3d::UnitY(), Eigen::Vector3d::UnitZ()}) {
    pixels_per_meter = std::max(pixels_per_meter,
                                (projectPoint(origin + axis) - projectPoint(origin)).norm());
  }
  const double length =
      pixels_per_meter > 1.0f ? std::clamp(90.0 / static_cast<double>(pixels_per_meter), 0.4, 12.0) : 1.5;
  return origin + Eigen::Vector3d(0.0, 0.0, length * 0.42);
}

Eigen::Vector2f SceneView::projectPoint(const Eigen::Vector3d& world) const {
  const Eigen::Vector4f clip =
      mvpMatrix() * Eigen::Vector4f(static_cast<float>(world.x()), static_cast<float>(world.y()),
                                    static_cast<float>(world.z()), 1.0f);
  if (clip.w() <= 1.0e-5f) {
    return Eigen::Vector2f(-1.0e6f, -1.0e6f);
  }
  const Eigen::Vector3f ndc = clip.head<3>() / clip.w();
  const float width = static_cast<float>(std::max(this->width(), 1));
  const float height = static_cast<float>(std::max(this->height(), 1));
  return Eigen::Vector2f((ndc.x() * 0.5f + 0.5f) * width,
                         (1.0f - (ndc.y() * 0.5f + 0.5f)) * height);
}

void SceneView::rebuildGizmos() {
  gizmo_lines_.clear();
  const float yaw = yaw_deg_ * static_cast<float>(M_PI) / 180.0f;
  const float pitch = pitch_deg_ * static_cast<float>(M_PI) / 180.0f;
  const Eigen::Vector3d eye =
      target_.cast<double>() +
      Eigen::Vector3d(std::cos(pitch) * std::cos(yaw), std::cos(pitch) * std::sin(yaw), std::sin(pitch)) *
          static_cast<double>(distance_);
  auto push = [&](const Eigen::Vector3d& point, float r, float g, float b) {
    gizmo_lines_.push_back(static_cast<float>(point.x()));
    gizmo_lines_.push_back(static_cast<float>(point.y()));
    gizmo_lines_.push_back(static_cast<float>(point.z()));
    gizmo_lines_.push_back(0.0f);
    gizmo_lines_.push_back(0.0f);
    gizmo_lines_.push_back(1.0f);
    gizmo_lines_.push_back(r);
    gizmo_lines_.push_back(g);
    gizmo_lines_.push_back(b);
  };
  auto face = [&](const Eigen::Vector3d& p0, const Eigen::Vector3d& p1, const Eigen::Vector3d& p2, float r,
                  float g, float b) {
    push(p0, r, g, b);
    push(p1, r, g, b);
    push(p2, r, g, b);
  };
  // Screen-facing ribbons. Core OpenGL ignores a line width above one pixel.
  auto ribbon = [&](const Eigen::Vector3d& from, const Eigen::Vector3d& to, double pixels, float r,
                    float g, float b) {
    Eigen::Vector3d dir = to - from;
    const double span = dir.norm();
    if (span < 1.0e-8) {
      return;
    }
    dir /= span;
    Eigen::Vector3d view = eye - 0.5 * (from + to);
    if (view.norm() < 1.0e-8) {
      view = Eigen::Vector3d::UnitZ();
    }
    view.normalize();
    Eigen::Vector3d side = dir.cross(view);
    if (side.norm() < 1.0e-4) {
      side = dir.cross(Eigen::Vector3d::UnitZ());
    }
    side.normalize();
    const float ppm = (projectPoint(from + side) - projectPoint(from)).norm();
    const double half = ppm > 1.0f ? (pixels * 0.5) / static_cast<double>(ppm) : 0.03;
    const Eigen::Vector3d offset = side * half;
    face(from - offset, to - offset, to + offset, r, g, b);
    face(from - offset, to + offset, from + offset, r, g, b);
  };
  auto arrowHead = [&](const Eigen::Vector3d& tip, const Eigen::Vector3d& direction, double pixels,
                       float r, float g, float b) {
    Eigen::Vector3d view = eye - tip;
    if (view.norm() < 1.0e-8) {
      view = Eigen::Vector3d::UnitZ();
    }
    view.normalize();
    Eigen::Vector3d side = direction.cross(view);
    if (side.norm() < 1.0e-4) {
      side = direction.cross(Eigen::Vector3d::UnitZ());
    }
    side.normalize();
    const float ppm = (projectPoint(tip + side) - projectPoint(tip)).norm();
    const double reach = ppm > 1.0f ? (pixels * 2.4) / static_cast<double>(ppm) : 0.12;
    const double half = ppm > 1.0f ? (pixels * 1.15) / static_cast<double>(ppm) : 0.06;
    const Eigen::Vector3d base = tip - direction * reach;
    face(tip, base + side * half, base - side * half, r, g, b);
  };
  for (int i = 0; i < static_cast<int>(waypoints_.size()); ++i) {
    if (i > 0) {
      ribbon(waypoints_[static_cast<std::size_t>(i - 1)].position,
             waypoints_[static_cast<std::size_t>(i)].position, 2.5, 0.55f, 0.58f, 0.62f);
    }
  }
  for (int i = 0; i < static_cast<int>(waypoints_.size()); ++i) {
    const WaypointMarker& marker = waypoints_[static_cast<std::size_t>(i)];
    const bool selected = i == selected_waypoint_;
    const float cr = selected ? 1.0f : 0.95f;
    const float cg = selected ? 0.9f : 0.55f;
    const float cb = selected ? 0.35f : 0.22f;
    const double arm_pixels = selected ? 10.0 : 7.0;
    ribbon(marker.position - Eigen::Vector3d(0.2, 0, 0), marker.position + Eigen::Vector3d(0.2, 0, 0),
           arm_pixels, cr, cg, cb);
    ribbon(marker.position - Eigen::Vector3d(0, 0.2, 0), marker.position + Eigen::Vector3d(0, 0.2, 0),
           arm_pixels, cr, cg, cb);
    ribbon(marker.position - Eigen::Vector3d(0, 0, 0.2), marker.position + Eigen::Vector3d(0, 0, 0.2),
           arm_pixels, cr, cg, cb);
    if (!selected) {
      continue;
    }
    float pixels_per_meter = 0.0f;
    for (const Eigen::Vector3d& axis :
         {Eigen::Vector3d::UnitX(), Eigen::Vector3d::UnitY(), Eigen::Vector3d::UnitZ()}) {
      pixels_per_meter = std::max(
          pixels_per_meter, (projectPoint(marker.position + axis) - projectPoint(marker.position)).norm());
    }
    const double length =
        pixels_per_meter > 1.0f ? std::clamp(90.0 / static_cast<double>(pixels_per_meter), 0.4, 12.0) : 1.5;
    const Eigen::Vector3d origin = marker.position;
    const Eigen::Vector3d axes[3] = {Eigen::Vector3d::UnitX(), Eigen::Vector3d::UnitY(),
                                     Eigen::Vector3d::UnitZ()};
    const float color[3][3] = {{0.90f, 0.25f, 0.22f}, {0.25f, 0.78f, 0.32f}, {0.28f, 0.52f, 0.95f}};
    constexpr double kAxisPixels = 7.0;
    for (int axis = 0; axis < 3; ++axis) {
      const Eigen::Vector3d& direction = axes[axis];
      const double head = pixels_per_meter > 1.0f ? (kAxisPixels * 2.4) / pixels_per_meter : length * 0.18;
      const Eigen::Vector3d positive = origin + direction * length;
      const Eigen::Vector3d negative = origin - direction * length;
      ribbon(negative + direction * head, positive - direction * head, kAxisPixels, color[axis][0],
             color[axis][1], color[axis][2]);
      arrowHead(positive, direction, kAxisPixels, color[axis][0], color[axis][1], color[axis][2]);
      arrowHead(negative, -direction, kAxisPixels, color[axis][0], color[axis][1], color[axis][2]);
    }
    const Eigen::Vector3d ring = yawRingCenter(origin);
    const double radius = length * 0.72;
    const Eigen::Vector3d heading(std::cos(marker.yaw), std::sin(marker.yaw), 0.0);
    ribbon(ring, ring + heading * radius, 6.0, 0.95f, 0.78f, 0.20f);
    Eigen::Vector3d previous = ring + Eigen::Vector3d(radius, 0.0, 0.0);
    constexpr int kSegments = 36;
    for (int step = 1; step <= kSegments; ++step) {
      const double angle = 2.0 * M_PI * step / kSegments;
      const Eigen::Vector3d point = ring + Eigen::Vector3d(std::cos(angle), std::sin(angle), 0.0) * radius;
      ribbon(previous, point, 6.0, 0.95f, 0.78f, 0.20f);
      previous = point;
    }
  }
  gizmo_dirty_ = true;
}

bool planeAngle(const Eigen::Matrix4f& mvp, int width, int height, const QPoint& pos,
                const Eigen::Vector3d& center, double& angle) {
  const float x = (2.0f * static_cast<float>(pos.x()) / std::max(width, 1)) - 1.0f;
  const float y = 1.0f - (2.0f * static_cast<float>(pos.y()) / std::max(height, 1));
  const Eigen::Matrix4f inverse = mvp.inverse();
  Eigen::Vector4f near_point = inverse * Eigen::Vector4f(x, y, -1.0f, 1.0f);
  Eigen::Vector4f far_point = inverse * Eigen::Vector4f(x, y, 1.0f, 1.0f);
  if (std::abs(near_point.w()) < 1.0e-8f || std::abs(far_point.w()) < 1.0e-8f) {
    return false;
  }
  near_point /= near_point.w();
  far_point /= far_point.w();
  const Eigen::Vector3d origin = near_point.head<3>().cast<double>();
  const Eigen::Vector3d direction = (far_point.head<3>() - near_point.head<3>()).cast<double>();
  if (std::abs(direction.z()) < 1.0e-8) {
    return false;
  }
  const double scale = (center.z() - origin.z()) / direction.z();
  if (scale < 0.0) {
    return false;
  }
  const Eigen::Vector3d hit = origin + scale * direction;
  angle = std::atan2(hit.y() - center.y(), hit.x() - center.x());
  return true;
}

float segmentDistance(const Eigen::Vector2f& point, const Eigen::Vector2f& from,
                      const Eigen::Vector2f& to) {
  const Eigen::Vector2f span = to - from;
  const float length2 = span.squaredNorm();
  if (length2 < 1.0e-6f) {
    return (point - from).norm();
  }
  const float t = std::clamp((point - from).dot(span) / length2, 0.0f, 1.0f);
  return (point - (from + t * span)).norm();
}

SceneView::Grab SceneView::grabAt(const QPoint& pos, int& index) const {
  index = -1;
  if (waypoints_.empty()) {
    return Grab::None;
  }
  const Eigen::Vector2f cursor(static_cast<float>(pos.x()), static_cast<float>(pos.y()));
  float best = 18.0f;
  Grab part = Grab::None;
  if (selected_waypoint_ < 0 || selected_waypoint_ >= static_cast<int>(waypoints_.size())) {
    best = 16.0f;
    for (int i = 0; i < static_cast<int>(waypoints_.size()); ++i) {
      const float body =
          (cursor - projectPoint(waypoints_[static_cast<std::size_t>(i)].position)).norm();
      if (body < best) {
        best = body;
        part = Grab::Body;
        index = i;
      }
    }
    return part;
  }
  const WaypointMarker& marker = waypoints_[static_cast<std::size_t>(selected_waypoint_)];
  float pixels_per_meter = 0.0f;
  for (const Eigen::Vector3d& axis :
       {Eigen::Vector3d::UnitX(), Eigen::Vector3d::UnitY(), Eigen::Vector3d::UnitZ()}) {
    pixels_per_meter = std::max(
        pixels_per_meter, (projectPoint(marker.position + axis) - projectPoint(marker.position)).norm());
  }
  const double length =
      pixels_per_meter > 1.0f ? std::clamp(90.0 / static_cast<double>(pixels_per_meter), 0.4, 12.0) : 1.5;
  const Grab axis_grab[3] = {Grab::X, Grab::Y, Grab::Z};
  const Eigen::Vector3d axes[3] = {Eigen::Vector3d::UnitX(), Eigen::Vector3d::UnitY(),
                                   Eigen::Vector3d::UnitZ()};
  // The frame wins over the center cross, so a Shift-drag on an axis moves it.
  best = 18.0f;
  part = Grab::None;
  index = -1;
  for (int axis = 0; axis < 3; ++axis) {
    const float distance = segmentDistance(cursor, projectPoint(marker.position - axes[axis] * length),
                                           projectPoint(marker.position + axes[axis] * length));
    if (distance < 16.0f && (part == Grab::None || distance < best)) {
      best = distance;
      part = axis_grab[axis];
      index = selected_waypoint_;
    }
  }
  const Eigen::Vector3d ring = yawRingCenter(marker.position);
  const double radius = length * 0.72;
  Eigen::Vector2f previous = projectPoint(ring + Eigen::Vector3d(radius, 0.0, 0.0));
  constexpr int kSegments = 28;
  for (int step = 1; step <= kSegments; ++step) {
    const double angle = 2.0 * M_PI * step / kSegments;
    const Eigen::Vector2f point =
        projectPoint(ring + Eigen::Vector3d(std::cos(angle), std::sin(angle), 0.0) * radius);
    const float distance = segmentDistance(cursor, previous, point);
    if (distance < 16.0f && (part == Grab::None || distance < best)) {
      best = distance;
      part = Grab::Yaw;
      index = selected_waypoint_;
    }
    previous = point;
  }
  if (part != Grab::None) {
    return part;
  }
  best = 16.0f;
  for (int i = 0; i < static_cast<int>(waypoints_.size()); ++i) {
    const float body = (cursor - projectPoint(waypoints_[static_cast<std::size_t>(i)].position)).norm();
    if (body < best) {
      best = body;
      part = Grab::Body;
      index = i;
    }
  }
  return part;
}

void SceneView::dragGrab(const QPoint& pos) {
  if (grab_ == Grab::None || grab_index_ < 0 || grab_index_ >= static_cast<int>(waypoints_.size())) {
    return;
  }
  WaypointMarker& marker = waypoints_[static_cast<std::size_t>(grab_index_)];
  if (grab_ == Grab::Yaw) {
    double pointer = 0.0;
    if (!planeAngle(mvpMatrix(), width(), height(), pos, yawRingCenter(grab_position_), pointer)) {
      return;
    }
    double delta = pointer - grab_pointer_;
    if (delta > M_PI) {
      delta -= 2.0 * M_PI;
    } else if (delta < -M_PI) {
      delta += 2.0 * M_PI;
    }
    grab_pointer_ = pointer;
    grab_yaw_ += delta;
    marker.yaw = grab_yaw_;
  } else if (grab_ == Grab::X || grab_ == Grab::Y || grab_ == Grab::Z) {
    const Eigen::Vector3d axis = grab_ == Grab::X   ? Eigen::Vector3d::UnitX()
                                 : grab_ == Grab::Y ? Eigen::Vector3d::UnitY()
                                                    : Eigen::Vector3d::UnitZ();
    const Eigen::Vector2f screen = projectPoint(grab_position_ + axis) - projectPoint(grab_position_);
    if (screen.squaredNorm() < 4.0f) {
      return;
    }
    const Eigen::Vector2f mouse(static_cast<float>(pos.x() - grab_mouse_.x()),
                                static_cast<float>(pos.y() - grab_mouse_.y()));
    const double meters = static_cast<double>(mouse.dot(screen) / screen.squaredNorm());
    marker.position = grab_position_ + axis * meters;
  }
  rebuildGizmos();
  if (on_waypoint_pose_) {
    on_waypoint_pose_(grab_index_, marker.position, marker.yaw);
  }
  update();
}

Eigen::Matrix4f SceneView::viewMatrix() const {
  const float yaw = yaw_deg_ * static_cast<float>(M_PI) / 180.0f;
  const float pitch = pitch_deg_ * static_cast<float>(M_PI) / 180.0f;
  Eigen::Vector3f offset(std::cos(pitch) * std::cos(yaw), std::cos(pitch) * std::sin(yaw),
                         std::sin(pitch));
  return lookAt(target_ + offset * distance_, target_, Eigen::Vector3f::UnitZ());
}

Eigen::Vector3f SceneView::cameraRight() const {
  const float yaw = yaw_deg_ * static_cast<float>(M_PI) / 180.0f;
  const float pitch = pitch_deg_ * static_cast<float>(M_PI) / 180.0f;
  const Eigen::Vector3f forward(-std::cos(pitch) * std::cos(yaw), -std::cos(pitch) * std::sin(yaw),
                                -std::sin(pitch));
  Eigen::Vector3f right = forward.cross(Eigen::Vector3f::UnitZ());
  if (right.norm() < 1e-4f) {
    return Eigen::Vector3f::UnitX();
  }
  return right.normalized();
}

Eigen::Vector3f SceneView::cameraUp() const {
  const float yaw = yaw_deg_ * static_cast<float>(M_PI) / 180.0f;
  const float pitch = pitch_deg_ * static_cast<float>(M_PI) / 180.0f;
  const Eigen::Vector3f forward(-std::cos(pitch) * std::cos(yaw), -std::cos(pitch) * std::sin(yaw),
                                -std::sin(pitch));
  return cameraRight().cross(forward).normalized();
}

void SceneView::paintGL() {
  if (!gl_ready_ || !program_.isLinked()) {
    glClearColor(0.12f, 0.13f, 0.15f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    return;
  }
  if (opaque_dirty_) {
    upload(opaque_, opaque_vertices_, &opaque_indices_);
    opaque_dirty_ = false;
  }
  if (planes_dirty_) {
    upload(planes_, plane_vertices_, &plane_indices_);
    planes_dirty_ = false;
  }
  if (textured_dirty_) {
    uploadTextured();
    textured_dirty_ = false;
  }
  if (points_dirty_) {
    upload(points_, point_vertices_, nullptr);
    points_dirty_ = false;
  }
  if (sensor_dirty_) {
    upload(sensor_, sensor_lines_, nullptr);
    sensor_dirty_ = false;
  }
  if (path_dirty_) {
    upload(path_, path_lines_, nullptr);
    path_dirty_ = false;
  }
  if (gizmo_dirty_) {
    upload(gizmo_, gizmo_lines_, nullptr);
    gizmo_dirty_ = false;
  }

  glClearColor(0.12f, 0.13f, 0.15f, 1.0f);
  glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
  glDisable(GL_BLEND);

  const Eigen::Matrix4f mvp = mvpMatrix();
  const float pixel_scale = static_cast<float>(devicePixelRatioF());

  program_.bind();
  glUniformMatrix4fv(mvp_location_, 1, GL_FALSE, mvp.data());
  glUniform1f(point_size_location_, point_size_ * pixel_scale);
  glUniform1f(depth_bias_location_, 0.0f);
  glUniform1i(lighting_location_, 1);
  glUniform1f(alpha_location_, 1.0f);
  glUniform1i(use_texture_location_, 0);
  glActiveTexture(GL_TEXTURE0);
  glBindTexture(GL_TEXTURE_2D, dummy_texture_);

  if (show_world_) {
    if (polygon_mode_ != nullptr) {
      polygon_mode_(GL_FRONT_AND_BACK, wireframe_ ? GL_LINE : GL_FILL);
    }
    draw(opaque_, GL_TRIANGLES);
    for (const TexturedGpu& part : textured_gpu_) {
      glUniform1i(use_texture_location_, 1);
      glBindTexture(GL_TEXTURE_2D, part.texture);
      draw(part.geometry, GL_TRIANGLES);
    }
    glUniform1i(use_texture_location_, 0);
    glBindTexture(GL_TEXTURE_2D, dummy_texture_);
    if (polygon_mode_ != nullptr) {
      polygon_mode_(GL_FRONT_AND_BACK, GL_FILL);
    }
  }

  if (show_points_) {
    glUniform1i(lighting_location_, 0);
    glUniform1f(depth_bias_location_, 0.0012f);
    draw(points_, GL_POINTS);
    glUniform1f(depth_bias_location_, 0.0f);
  }

  if (show_world_) {
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glDepthMask(GL_FALSE);
    glUniform1i(lighting_location_, 1);
    glUniform1f(alpha_location_, 0.38f);
    draw(planes_, GL_TRIANGLES);
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);
    glUniform1f(alpha_location_, 1.0f);
  }

  glUniform1i(lighting_location_, 0);
  if (show_path_) {
    draw(path_, GL_LINES);
  }
  if (show_sensor_) {
    draw(sensor_, GL_LINES);
  }
  glDisable(GL_DEPTH_TEST);
  draw(gizmo_, GL_TRIANGLES);
  glEnable(GL_DEPTH_TEST);
  program_.release();
}

void SceneView::mousePressEvent(QMouseEvent* event) {
  last_pos_ = eventPosition(event);
  setFocus();
  grab_ = Grab::None;
  // Shift chooses the frame. A plain left drag always orbits, even on top of an axis.
  if (event->button() == Qt::LeftButton && (event->modifiers() & Qt::ShiftModifier)) {
    int index = -1;
    const Grab part = grabAt(last_pos_, index);
    if (part != Grab::None && index >= 0) {
      grab_ = part;
      grab_index_ = index;
      grab_position_ = waypoints_[static_cast<std::size_t>(index)].position;
      grab_yaw_ = waypoints_[static_cast<std::size_t>(index)].yaw;
      grab_mouse_ = last_pos_;
      grab_pointer_ = 0.0;
      if (part == Grab::Yaw) {
        planeAngle(mvpMatrix(), width(), height(), last_pos_, yawRingCenter(grab_position_),
                   grab_pointer_);
      }
      if (index != selected_waypoint_ && on_waypoint_select_) {
        on_waypoint_select_(index);
      }
      selected_waypoint_ = index;
      event->accept();
      return;
    }
  }
  event->accept();
}

void SceneView::mouseReleaseEvent(QMouseEvent* event) {
  if (event->button() == Qt::LeftButton) {
    grab_ = Grab::None;
  }
  QOpenGLWidget::mouseReleaseEvent(event);
}

void SceneView::mouseMoveEvent(QMouseEvent* event) {
  const QPoint pos = eventPosition(event);
  const QPoint delta = pos - last_pos_;
  last_pos_ = pos;
  if ((event->buttons() & Qt::LeftButton) && grab_ != Grab::None) {
    if (grab_ != Grab::Body) {
      dragGrab(pos);
    }
    return;
  }
  if (event->buttons() & Qt::LeftButton) {
    yaw_deg_ -= static_cast<float>(delta.x()) * 0.35f;
    pitch_deg_ = std::clamp(pitch_deg_ + static_cast<float>(delta.y()) * 0.30f, -85.0f, 85.0f);
    update();
  } else if (event->buttons() & (Qt::RightButton | Qt::MiddleButton)) {
    const float scale = distance_ * 0.0018f;
    target_ -= cameraRight() * (static_cast<float>(delta.x()) * scale);
    target_ += cameraUp() * (static_cast<float>(delta.y()) * scale);
    update();
  }
}

void SceneView::wheelEvent(QWheelEvent* event) {
  const float steps = static_cast<float>(event->angleDelta().y()) / 120.0f;
  distance_ = std::clamp(distance_ * std::pow(0.86f, steps), 0.3f, 5000.0f);
  update();
  event->accept();
}

void SceneView::keyPressEvent(QKeyEvent* event) {
  if (event->key() == Qt::Key_F && has_frame_) {
    frameScene(framed_min_, framed_max_);
    return;
  }
  if (event->key() == Qt::Key_Space && on_space_) {
    on_space_();
    return;
  }
  QOpenGLWidget::keyPressEvent(event);
}

}  // namespace lidar_sim
