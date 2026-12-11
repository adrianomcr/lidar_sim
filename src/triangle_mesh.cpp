#include "lidar_sim/triangle_mesh.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace lidar_sim {
namespace {

std::string lower(std::string text) {
  for (char& c : text) {
    c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  }
  return text;
}

std::string strip(std::string line) {
  if (!line.empty() && line.back() == '\r') {
    line.pop_back();
  }
  return line;
}

int scalarBytes(const std::string& type) {
  const std::string name = lower(type);
  if (name == "char" || name == "uchar" || name == "int8" || name == "uint8") {
    return 1;
  }
  if (name == "short" || name == "ushort" || name == "int16" || name == "uint16") {
    return 2;
  }
  if (name == "int" || name == "uint" || name == "int32" || name == "uint32" || name == "float" ||
      name == "float32") {
    return 4;
  }
  if (name == "double" || name == "float64") {
    return 8;
  }
  throw std::runtime_error("Unsupported PLY type '" + type + "'");
}

struct Property {
  std::string name;
  bool list = false;
  int size = 0;
  int count_size = 0;
  int index_size = 0;
};

struct Element {
  std::string name;
  int count = 0;
  std::vector<Property> properties;
};

double readNumber(const unsigned char* bytes, int size, bool big_endian) {
  unsigned char ordered[8] = {};
  if (big_endian) {
    for (int i = 0; i < size; ++i) {
      ordered[i] = bytes[size - 1 - i];
    }
  } else {
    std::memcpy(ordered, bytes, static_cast<std::size_t>(size));
  }
  if (size == 4 && (bytes != nullptr)) {
    // float and int are both 4 bytes. Coordinates are floats; indices are ints.
  }
  if (size == 8) {
    double value = 0.0;
    std::memcpy(&value, ordered, 8);
    return value;
  }
  if (size == 4) {
    float value = 0.0f;
    std::memcpy(&value, ordered, 4);
    return static_cast<double>(value);
  }
  if (size == 2) {
    std::uint16_t value = 0;
    std::memcpy(&value, ordered, 2);
    return static_cast<double>(value);
  }
  return static_cast<double>(ordered[0]);
}

std::int64_t readIndex(const unsigned char* bytes, int size, bool big_endian) {
  unsigned char ordered[8] = {};
  if (big_endian) {
    for (int i = 0; i < size; ++i) {
      ordered[i] = bytes[size - 1 - i];
    }
  } else {
    std::memcpy(ordered, bytes, static_cast<std::size_t>(size));
  }
  std::uint64_t value = 0;
  std::memcpy(&value, ordered, static_cast<std::size_t>(size));
  return static_cast<std::int64_t>(value);
}

void addTriangle(TriangleMesh& mesh, std::int64_t a, std::int64_t b, std::int64_t c) {
  const auto count = static_cast<std::int64_t>(mesh.vertices.size());
  if (a < 0 || b < 0 || c < 0 || a >= count || b >= count || c >= count) {
    throw std::runtime_error("PLY face index is outside the vertex list");
  }
  mesh.triangles.emplace_back(static_cast<int>(a), static_cast<int>(b), static_cast<int>(c));
}

void fan(TriangleMesh& mesh, const std::vector<std::int64_t>& corners) {
  if (corners.size() < 3) {
    return;
  }
  for (std::size_t i = 1; i + 1 < corners.size(); ++i) {
    addTriangle(mesh, corners[0], corners[i], corners[i + 1]);
  }
}

void readAsciiVertices(std::istream& in, const Element& element, int x, int y, int z,
                       TriangleMesh& mesh) {
  for (int i = 0; i < element.count; ++i) {
    std::string line;
    if (!std::getline(in, line)) {
      throw std::runtime_error("PLY ended while reading vertices");
    }
    std::istringstream row(strip(line));
    float coordinates[3] = {};
    int seen = 0;
    for (std::size_t p = 0; p < element.properties.size(); ++p) {
      if (element.properties[p].list) {
        throw std::runtime_error("PLY vertex list properties are not supported");
      }
      double value = 0.0;
      if (!(row >> value)) {
        throw std::runtime_error("PLY vertex row is missing a value");
      }
      if (static_cast<int>(p) == x) {
        coordinates[0] = static_cast<float>(value);
      } else if (static_cast<int>(p) == y) {
        coordinates[1] = static_cast<float>(value);
      } else if (static_cast<int>(p) == z) {
        coordinates[2] = static_cast<float>(value);
      }
      ++seen;
    }
    (void)seen;
    if (!std::isfinite(coordinates[0]) || !std::isfinite(coordinates[1]) ||
        !std::isfinite(coordinates[2])) {
      throw std::runtime_error("PLY vertex is not finite");
    }
    mesh.vertices.emplace_back(coordinates[0], coordinates[1], coordinates[2]);
  }
}

void readAsciiFaces(std::istream& in, const Element& element, TriangleMesh& mesh) {
  const Property* list = nullptr;
  for (const Property& property : element.properties) {
    if (property.list) {
      list = &property;
      break;
    }
  }
  if (list == nullptr) {
    throw std::runtime_error("PLY face element has no vertex index list");
  }
  for (int i = 0; i < element.count; ++i) {
    std::string line;
    if (!std::getline(in, line)) {
      throw std::runtime_error("PLY ended while reading faces");
    }
    std::istringstream row(strip(line));
    for (const Property& property : element.properties) {
      if (!property.list) {
        double ignored = 0.0;
        if (!(row >> ignored)) {
          throw std::runtime_error("PLY face row is missing a value");
        }
        continue;
      }
      int count = 0;
      if (!(row >> count) || count < 0) {
        throw std::runtime_error("PLY face has a bad vertex count");
      }
      std::vector<std::int64_t> corners(static_cast<std::size_t>(count));
      for (int k = 0; k < count; ++k) {
        if (!(row >> corners[static_cast<std::size_t>(k)])) {
          throw std::runtime_error("PLY face is missing an index");
        }
      }
      fan(mesh, corners);
    }
  }
}

void skipAsciiElement(std::istream& in, const Element& element) {
  for (int i = 0; i < element.count; ++i) {
    std::string line;
    if (!std::getline(in, line)) {
      throw std::runtime_error("PLY ended while skipping '" + element.name + "'");
    }
  }
}

void readBinaryVertices(std::istream& in, const Element& element, int x, int y, int z,
                        bool big_endian, TriangleMesh& mesh) {
  int stride = 0;
  std::vector<int> offset(element.properties.size(), 0);
  for (std::size_t p = 0; p < element.properties.size(); ++p) {
    if (element.properties[p].list) {
      throw std::runtime_error("PLY vertex list properties are not supported");
    }
    offset[p] = stride;
    stride += element.properties[p].size;
  }
  std::vector<unsigned char> row(static_cast<std::size_t>(stride));
  for (int i = 0; i < element.count; ++i) {
    if (!in.read(reinterpret_cast<char*>(row.data()), stride)) {
      throw std::runtime_error("PLY ended while reading vertices");
    }
    const float coordinates[3] = {
        static_cast<float>(readNumber(row.data() + offset[static_cast<std::size_t>(x)],
                                      element.properties[static_cast<std::size_t>(x)].size, big_endian)),
        static_cast<float>(readNumber(row.data() + offset[static_cast<std::size_t>(y)],
                                      element.properties[static_cast<std::size_t>(y)].size, big_endian)),
        static_cast<float>(readNumber(row.data() + offset[static_cast<std::size_t>(z)],
                                      element.properties[static_cast<std::size_t>(z)].size, big_endian)),
    };
    if (!std::isfinite(coordinates[0]) || !std::isfinite(coordinates[1]) ||
        !std::isfinite(coordinates[2])) {
      throw std::runtime_error("PLY vertex is not finite");
    }
    mesh.vertices.emplace_back(coordinates[0], coordinates[1], coordinates[2]);
  }
}

void readBinaryFaces(std::istream& in, const Element& element, bool big_endian, TriangleMesh& mesh) {
  for (int i = 0; i < element.count; ++i) {
    for (const Property& property : element.properties) {
      if (!property.list) {
        std::vector<unsigned char> ignored(static_cast<std::size_t>(property.size));
        if (!in.read(reinterpret_cast<char*>(ignored.data()), property.size)) {
          throw std::runtime_error("PLY ended while reading faces");
        }
        continue;
      }
      unsigned char count_bytes[8] = {};
      if (!in.read(reinterpret_cast<char*>(count_bytes), property.count_size)) {
        throw std::runtime_error("PLY ended while reading a face");
      }
      const auto count = static_cast<int>(readIndex(count_bytes, property.count_size, big_endian));
      if (count < 0 || count > 1000000) {
        throw std::runtime_error("PLY face has a bad vertex count");
      }
      std::vector<std::int64_t> corners(static_cast<std::size_t>(count));
      for (int k = 0; k < count; ++k) {
        unsigned char index_bytes[8] = {};
        if (!in.read(reinterpret_cast<char*>(index_bytes), property.index_size)) {
          throw std::runtime_error("PLY face is missing an index");
        }
        corners[static_cast<std::size_t>(k)] = readIndex(index_bytes, property.index_size, big_endian);
      }
      fan(mesh, corners);
    }
  }
}

void skipBinaryElement(std::istream& in, const Element& element, bool big_endian) {
  for (int i = 0; i < element.count; ++i) {
    for (const Property& property : element.properties) {
      int bytes = property.size;
      if (property.list) {
        unsigned char count_bytes[8] = {};
        if (!in.read(reinterpret_cast<char*>(count_bytes), property.count_size)) {
          throw std::runtime_error("PLY ended while skipping '" + element.name + "'");
        }
        const auto count = readIndex(count_bytes, property.count_size, big_endian);
        bytes = static_cast<int>(count) * property.index_size;
        if (count < 0 || bytes < 0) {
          throw std::runtime_error("PLY list in '" + element.name + "' has a bad count");
        }
      }
      if (bytes > 0 && !in.ignore(bytes)) {
        throw std::runtime_error("PLY ended while skipping '" + element.name + "'");
      }
    }
  }
}

void checkCount(int count, const std::string& name) {
  if (count < 0 || count > 100000000) {
    throw std::runtime_error("PLY element '" + name + "' has an implausible count");
  }
}

struct Box {
  Eigen::Vector3f bmin = Eigen::Vector3f::Constant(std::numeric_limits<float>::infinity());
  Eigen::Vector3f bmax = Eigen::Vector3f::Constant(-std::numeric_limits<float>::infinity());

  void add(const Eigen::Vector3f& point) {
    bmin = bmin.cwiseMin(point);
    bmax = bmax.cwiseMax(point);
  }
};

Box triangleBox(const MeshTriangle& triangle) {
  Box box;
  box.add(triangle.v0);
  box.add(triangle.v0 + triangle.e1);
  box.add(triangle.v0 + triangle.e2);
  const float pad = 1.0e-4f;
  box.bmin.array() -= pad;
  box.bmax.array() += pad;
  return box;
}

int buildNode(const std::vector<MeshTriangle>& triangles, const std::vector<Eigen::Vector3f>& centroids,
              std::vector<int>& indices, int start, int end, std::vector<MeshBvh::Node>& nodes) {
  constexpr int kLeaf = 8;
  MeshBvh::Node node;
  Box box;
  for (int i = start; i < end; ++i) {
    const Box one = triangleBox(triangles[static_cast<std::size_t>(indices[static_cast<std::size_t>(i)])]);
    box.add(one.bmin);
    box.add(one.bmax);
  }
  node.bmin = box.bmin;
  node.bmax = box.bmax;
  const int count = end - start;
  if (count <= kLeaf) {
    node.start = start;
    node.count = count;
    const int index = static_cast<int>(nodes.size());
    nodes.push_back(node);
    return index;
  }

  Box centroid_box;
  for (int i = start; i < end; ++i) {
    centroid_box.add(centroids[static_cast<std::size_t>(indices[static_cast<std::size_t>(i)])]);
  }
  const Eigen::Vector3f extent = centroid_box.bmax - centroid_box.bmin;
  int axis = 0;
  if (extent.y() > extent.x()) {
    axis = 1;
  }
  if (extent.z() > extent[axis]) {
    axis = 2;
  }
  const auto begin = indices.begin() + start;
  const auto middle = begin + count / 2;
  std::nth_element(begin, middle, indices.begin() + end, [&](int a, int b) {
    return centroids[static_cast<std::size_t>(a)][axis] < centroids[static_cast<std::size_t>(b)][axis];
  });

  const int index = static_cast<int>(nodes.size());
  nodes.push_back(MeshBvh::Node{});
  const int left = buildNode(triangles, centroids, indices, start, start + count / 2, nodes);
  const int right = buildNode(triangles, centroids, indices, start + count / 2, end, nodes);
  nodes[static_cast<std::size_t>(index)].bmin = node.bmin;
  nodes[static_cast<std::size_t>(index)].bmax = node.bmax;
  nodes[static_cast<std::size_t>(index)].left = left;
  nodes[static_cast<std::size_t>(index)].right = right;
  return index;
}

float hitTriangle(const Eigen::Vector3f& origin, const Eigen::Vector3f& direction, const MeshTriangle& triangle) {
  constexpr float kEps = 1.0e-8f;
  const Eigen::Vector3f p = direction.cross(triangle.e2);
  const float det = triangle.e1.dot(p);
  if (std::abs(det) < kEps) {
    return std::numeric_limits<float>::infinity();
  }
  const float inv = 1.0f / det;
  const Eigen::Vector3f tvec = origin - triangle.v0;
  const float u = tvec.dot(p) * inv;
  if (u < 0.0f || u > 1.0f) {
    return std::numeric_limits<float>::infinity();
  }
  const Eigen::Vector3f q = tvec.cross(triangle.e1);
  const float v = direction.dot(q) * inv;
  if (v < 0.0f || u + v > 1.0f) {
    return std::numeric_limits<float>::infinity();
  }
  const float t = triangle.e2.dot(q) * inv;
  return t > 1.0e-4f ? t : std::numeric_limits<float>::infinity();
}

bool hitBox(const Eigen::Vector3f& origin, const Eigen::Vector3f& direction, const Eigen::Vector3f& bmin,
            const Eigen::Vector3f& bmax, float limit) {
  float tmin = 0.0f;
  float tmax = limit;
  for (int axis = 0; axis < 3; ++axis) {
    const float delta = direction[axis];
    if (std::abs(delta) < 1.0e-20f) {
      if (origin[axis] < bmin[axis] || origin[axis] > bmax[axis]) {
        return false;
      }
      continue;
    }
    const float inv = 1.0f / delta;
    const float t1 = (bmin[axis] - origin[axis]) * inv;
    const float t2 = (bmax[axis] - origin[axis]) * inv;
    tmin = std::max(tmin, std::min(t1, t2));
    tmax = std::min(tmax, std::max(t1, t2));
  }
  return tmax >= tmin;
}

}  // namespace

bool isTriangleMeshPath(const std::string& path) {
  const auto dot = path.find_last_of('.');
  if (dot == std::string::npos) {
    return false;
  }
  return lower(path.substr(dot)) == ".ply";
}

TriangleMesh loadTriangleMesh(const std::string& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) {
    throw std::runtime_error("Could not open mesh '" + path + "'");
  }
  std::string line;
  if (!std::getline(in, line) || strip(line) != "ply") {
    throw std::runtime_error("'" + path + "' is not a PLY file");
  }

  bool ascii = false;
  bool binary = false;
  bool big_endian = false;
  std::vector<Element> elements;
  while (std::getline(in, line)) {
    line = strip(line);
    if (line.empty() || line.rfind("comment", 0) == 0 || line.rfind("obj_info", 0) == 0) {
      continue;
    }
    if (line == "end_header") {
      break;
    }
    std::istringstream row(line);
    std::string tag;
    row >> tag;
    if (tag == "format") {
      std::string format;
      row >> format;
      format = lower(format);
      ascii = format == "ascii";
      binary = format == "binary_little_endian" || format == "binary_big_endian";
      big_endian = format == "binary_big_endian";
      if (!ascii && !binary) {
        throw std::runtime_error("Unsupported PLY format '" + format + "'");
      }
    } else if (tag == "element") {
      Element element;
      row >> element.name >> element.count;
      checkCount(element.count, element.name);
      elements.push_back(std::move(element));
    } else if (tag == "property") {
      if (elements.empty()) {
        throw std::runtime_error("PLY property appears before an element");
      }
      std::string first;
      row >> first;
      Property property;
      if (lower(first) == "list") {
        std::string count_type;
        std::string index_type;
        row >> count_type >> index_type >> property.name;
        property.list = true;
        property.count_size = scalarBytes(count_type);
        property.index_size = scalarBytes(index_type);
      } else {
        row >> property.name;
        property.size = scalarBytes(first);
      }
      elements.back().properties.push_back(std::move(property));
    } else {
      throw std::runtime_error("Unsupported PLY header line '" + line + "'");
    }
  }
  if (!ascii && !binary) {
    throw std::runtime_error("PLY header has no format");
  }
  bool has_faces = false;
  for (const Element& element : elements) {
    if (lower(element.name) == "face" && element.count > 0) {
      has_faces = true;
    }
  }
  if (!has_faces) {
    throw std::runtime_error("PLY '" + path + "' has no faces. A mesh needs triangles; a point cloud does not.");
  }

  TriangleMesh mesh;
  for (const Element& element : elements) {
    const std::string name = lower(element.name);
    if (name == "vertex") {
      int x = -1;
      int y = -1;
      int z = -1;
      for (std::size_t i = 0; i < element.properties.size(); ++i) {
        const std::string property = lower(element.properties[i].name);
        if (property == "x") {
          x = static_cast<int>(i);
        } else if (property == "y") {
          y = static_cast<int>(i);
        } else if (property == "z") {
          z = static_cast<int>(i);
        }
      }
      if (x < 0 || y < 0 || z < 0) {
        throw std::runtime_error("PLY vertices have no x y z properties");
      }
      mesh.vertices.reserve(static_cast<std::size_t>(element.count));
      if (ascii) {
        readAsciiVertices(in, element, x, y, z, mesh);
      } else {
        readBinaryVertices(in, element, x, y, z, big_endian, mesh);
      }
    } else if (name == "face") {
      mesh.triangles.reserve(static_cast<std::size_t>(element.count));
      if (ascii) {
        readAsciiFaces(in, element, mesh);
      } else {
        readBinaryFaces(in, element, big_endian, mesh);
      }
    } else if (ascii) {
      skipAsciiElement(in, element);
    } else {
      skipBinaryElement(in, element, big_endian);
    }
  }
  if (mesh.vertices.empty() || mesh.triangles.empty()) {
    throw std::runtime_error("PLY '" + path + "' has no triangles");
  }

  mesh.bounds_min = mesh.vertices.front().cast<double>();
  mesh.bounds_max = mesh.bounds_min;
  for (const Eigen::Vector3f& vertex : mesh.vertices) {
    const Eigen::Vector3d point = vertex.cast<double>();
    mesh.bounds_min = mesh.bounds_min.cwiseMin(point);
    mesh.bounds_max = mesh.bounds_max.cwiseMax(point);
  }
  return mesh;
}

MeshBvh buildMeshBvh(const TriangleMesh& mesh) {
  if (mesh.triangles.empty()) {
    throw std::invalid_argument("Cannot build a BVH from an empty mesh");
  }
  MeshBvh bvh;
  bvh.triangles.reserve(mesh.triangles.size());
  std::vector<Eigen::Vector3f> centroids;
  centroids.reserve(mesh.triangles.size());
  for (const Eigen::Vector3i& corner : mesh.triangles) {
    if (corner.minCoeff() < 0 || corner.maxCoeff() >= static_cast<int>(mesh.vertices.size())) {
      throw std::invalid_argument("Mesh triangle index is outside the vertex list");
    }
    const Eigen::Vector3f& v0 = mesh.vertices[static_cast<std::size_t>(corner.x())];
    const Eigen::Vector3f& v1 = mesh.vertices[static_cast<std::size_t>(corner.y())];
    const Eigen::Vector3f& v2 = mesh.vertices[static_cast<std::size_t>(corner.z())];
    MeshTriangle triangle;
    triangle.v0 = v0;
    triangle.e1 = v1 - v0;
    triangle.e2 = v2 - v0;
    bvh.triangles.push_back(triangle);
    centroids.push_back((v0 + v1 + v2) / 3.0f);
  }
  bvh.indices.resize(bvh.triangles.size());
  for (std::size_t i = 0; i < bvh.indices.size(); ++i) {
    bvh.indices[i] = static_cast<int>(i);
  }
  bvh.nodes.reserve(bvh.triangles.size() * 2);
  buildNode(bvh.triangles, centroids, bvh.indices, 0, static_cast<int>(bvh.triangles.size()), bvh.nodes);
  return bvh;
}

float castMeshRay(const MeshBvh& bvh, const Eigen::Vector3f& origin, const Eigen::Vector3f& direction) {
  if (bvh.nodes.empty()) {
    return std::numeric_limits<float>::infinity();
  }
  float best = std::numeric_limits<float>::infinity();
  int stack[128];
  int top = 0;
  stack[top++] = 0;
  while (top > 0) {
    const MeshBvh::Node& node = bvh.nodes[static_cast<std::size_t>(stack[--top])];
    if (!hitBox(origin, direction, node.bmin, node.bmax, best)) {
      continue;
    }
    const bool leaf = node.left < 0 && node.count > 0;
    if (leaf) {
      for (int i = 0; i < node.count; ++i) {
        const int index = bvh.indices[static_cast<std::size_t>(node.start + i)];
        best = std::min(best, hitTriangle(origin, direction, bvh.triangles[static_cast<std::size_t>(index)]));
      }
      continue;
    }
    if (top + 2 > static_cast<int>(sizeof(stack) / sizeof(stack[0]))) {
      continue;
    }
    if (node.left >= 0) {
      stack[top++] = node.left;
    }
    if (node.right >= 0) {
      stack[top++] = node.right;
    }
  }
  return best;
}

}  // namespace lidar_sim
