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
#include <unordered_map>
#include <utility>

#if defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-function"
#pragma GCC diagnostic ignored "-Wmissing-field-initializers"
#pragma GCC diagnostic ignored "-Wcast-qual"
#pragma GCC diagnostic ignored "-Wold-style-cast"
#pragma GCC diagnostic ignored "-Wsign-conversion"
#pragma GCC diagnostic ignored "-Wconversion"
#pragma GCC diagnostic ignored "-Wshadow"
#endif
#define STB_IMAGE_IMPLEMENTATION
#define STBI_ONLY_JPEG
#define STBI_ONLY_PNG
#define STBI_ONLY_BMP
#define STBI_ONLY_TGA
#define STBI_ONLY_PNM
#define STBI_NO_HDR
#define STBI_NO_LINEAR
#include "stb_image.h"
#if defined(__GNUC__)
#pragma GCC diagnostic pop
#endif

namespace lidar_sim {
namespace {

std::string lower(std::string text) {
  for (char& c : text) {
    c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  }
  return text;
}

std::string extensionOf(const std::string& path) {
  const auto dot = path.find_last_of('.');
  if (dot == std::string::npos) {
    return {};
  }
  return lower(path.substr(dot));
}

std::string strip(std::string line) {
  if (!line.empty() && line.back() == '\r') {
    line.pop_back();
  }
  return line;
}

std::string trim(std::string text) {
  text = strip(std::move(text));
  std::size_t first = 0;
  while (first < text.size() && std::isspace(static_cast<unsigned char>(text[first]))) {
    ++first;
  }
  std::size_t last = text.size();
  while (last > first && std::isspace(static_cast<unsigned char>(text[last - 1]))) {
    --last;
  }
  return text.substr(first, last - first);
}

/// Drops a `#` comment. A `#` inside a token is kept, so a filename may contain one.
std::string stripComment(const std::string& line) {
  for (std::size_t i = 0; i < line.size(); ++i) {
    if (line[i] == '#' && (i == 0 || std::isspace(static_cast<unsigned char>(line[i - 1])))) {
      return line.substr(0, i);
    }
  }
  return line;
}

std::string parentDirectory(const std::string& path) {
  const auto slash = path.find_last_of('/');
  if (slash == std::string::npos) {
    return {};
  }
  return path.substr(0, slash);
}

std::string normalizeSeparators(std::string path) {
  for (char& character : path) {
    if (character == '\\') {
      character = '/';
    }
  }
  return path;
}

std::string joinPath(const std::string& directory, const std::string& file) {
  if (file.empty() || directory.empty() || file.front() == '/') {
    return file;
  }
  if (directory.back() == '/') {
    return directory + file;
  }
  return directory + "/" + file;
}

bool isFloatType(const std::string& type) {
  const std::string name = lower(type);
  return name == "float" || name == "float32" || name == "double" || name == "float64";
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
  bool floating = false;
  int size = 0;
  int count_size = 0;
  int index_size = 0;
};

struct Element {
  std::string name;
  int count = 0;
  std::vector<Property> properties;
};

struct ColorSlots {
  int red = -1;
  int green = -1;
  int blue = -1;
  bool any() const { return red >= 0 && green >= 0 && blue >= 0; }
};

struct UvSlots {
  int u = -1;
  int v = -1;
  bool any() const { return u >= 0 && v >= 0; }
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

double readScalar(const unsigned char* bytes, int size, bool big_endian, bool floating) {
  if (floating) {
    return readNumber(bytes, size, big_endian);
  }
  return static_cast<double>(readIndex(bytes, size, big_endian));
}

/// Integer channels are divided by their full scale. Floats above 1.5 are 0–255 written as float.
Eigen::Vector3f rgbColor(double red, double green, double blue, bool floating, int bytes) {
  if (!floating) {
    double scale = 255.0;
    if (bytes == 2) {
      scale = 65535.0;
    }
    red /= scale;
    green /= scale;
    blue /= scale;
  } else if (red > 1.5 || green > 1.5 || blue > 1.5) {
    red /= 255.0;
    green /= 255.0;
    blue /= 255.0;
  }
  auto clamp01 = [](double value) {
    if (!std::isfinite(value) || value < 0.0) {
      return 0.0f;
    }
    if (value > 1.0) {
      return 1.0f;
    }
    return static_cast<float>(value);
  };
  return Eigen::Vector3f(clamp01(red), clamp01(green), clamp01(blue));
}

ColorSlots findColors(const Element& element) {
  ColorSlots named;
  ColorSlots abbreviated;
  for (std::size_t i = 0; i < element.properties.size(); ++i) {
    if (element.properties[i].list) {
      continue;
    }
    const std::string name = lower(element.properties[i].name);
    const int index = static_cast<int>(i);
    if (name == "red" || name == "diffuse_red") {
      named.red = index;
    } else if (name == "green" || name == "diffuse_green") {
      named.green = index;
    } else if (name == "blue" || name == "diffuse_blue") {
      named.blue = index;
    } else if (name == "r") {
      abbreviated.red = index;
    } else if (name == "g") {
      abbreviated.green = index;
    } else if (name == "b") {
      abbreviated.blue = index;
    }
  }
  return named.any() ? named : abbreviated;
}

UvSlots findUvs(const Element& element) {
  int u = -1;
  int v = -1;
  int s = -1;
  int t = -1;
  int texture_u = -1;
  int texture_v = -1;
  int texture_s = -1;
  int texture_t = -1;
  for (std::size_t i = 0; i < element.properties.size(); ++i) {
    if (element.properties[i].list) {
      continue;
    }
    const std::string name = lower(element.properties[i].name);
    const int index = static_cast<int>(i);
    if (name == "u") {
      u = index;
    } else if (name == "v") {
      v = index;
    } else if (name == "s") {
      s = index;
    } else if (name == "t") {
      t = index;
    } else if (name == "texture_u") {
      texture_u = index;
    } else if (name == "texture_v") {
      texture_v = index;
    } else if (name == "texture_s") {
      texture_s = index;
    } else if (name == "texture_t") {
      texture_t = index;
    }
  }
  UvSlots slots;
  if (u >= 0 && v >= 0) {
    slots.u = u;
    slots.v = v;
  } else if (texture_u >= 0 && texture_v >= 0) {
    slots.u = texture_u;
    slots.v = texture_v;
  } else if (s >= 0 && t >= 0) {
    slots.u = s;
    slots.v = t;
  } else if (texture_s >= 0 && texture_t >= 0) {
    slots.u = texture_s;
    slots.v = texture_t;
  }
  return slots;
}

void addTriangle(TriangleMesh& mesh, std::int64_t a, std::int64_t b, std::int64_t c) {
  const auto count = static_cast<std::int64_t>(mesh.vertices.size());
  if (a < 0 || b < 0 || c < 0 || a >= count || b >= count || c >= count) {
    throw std::runtime_error("Face index is outside the vertex list");
  }
  mesh.triangles.emplace_back(static_cast<int>(a), static_cast<int>(b), static_cast<int>(c));
}

int fan(TriangleMesh& mesh, const std::vector<std::int64_t>& corners) {
  if (corners.size() < 3) {
    return 0;
  }
  int added = 0;
  for (std::size_t i = 1; i + 1 < corners.size(); ++i) {
    addTriangle(mesh, corners[0], corners[i], corners[i + 1]);
    ++added;
  }
  return added;
}

void pushFaceColor(TriangleMesh& mesh, int added, const Eigen::Vector3f& color) {
  for (int i = 0; i < added; ++i) {
    mesh.face_colors.push_back(color);
  }
}

void readAsciiVertices(std::istream& in, const Element& element, int x, int y, int z,
                       const ColorSlots& colors, const UvSlots& uvs, TriangleMesh& mesh,
                       std::vector<Eigen::Vector2f>& vertex_uvs) {
  for (int i = 0; i < element.count; ++i) {
    std::string line;
    if (!std::getline(in, line)) {
      throw std::runtime_error("PLY ended while reading vertices");
    }
    std::istringstream row(strip(line));
    std::vector<double> values(element.properties.size());
    for (std::size_t p = 0; p < element.properties.size(); ++p) {
      if (element.properties[p].list) {
        throw std::runtime_error("PLY vertex list properties are not supported");
      }
      if (!(row >> values[p])) {
        throw std::runtime_error("PLY vertex row is missing a value");
      }
    }
    const float coordinates[3] = {static_cast<float>(values[static_cast<std::size_t>(x)]),
                                  static_cast<float>(values[static_cast<std::size_t>(y)]),
                                  static_cast<float>(values[static_cast<std::size_t>(z)])};
    if (!std::isfinite(coordinates[0]) || !std::isfinite(coordinates[1]) ||
        !std::isfinite(coordinates[2])) {
      throw std::runtime_error("PLY vertex is not finite");
    }
    mesh.vertices.emplace_back(coordinates[0], coordinates[1], coordinates[2]);
    if (colors.any()) {
      const Property& sample = element.properties[static_cast<std::size_t>(colors.red)];
      mesh.vertex_colors.push_back(rgbColor(values[static_cast<std::size_t>(colors.red)],
                                            values[static_cast<std::size_t>(colors.green)],
                                            values[static_cast<std::size_t>(colors.blue)],
                                            sample.floating, sample.size));
    }
    if (uvs.any()) {
      vertex_uvs.emplace_back(static_cast<float>(values[static_cast<std::size_t>(uvs.u)]),
                              static_cast<float>(values[static_cast<std::size_t>(uvs.v)]));
    }
  }
}

void readAsciiFaces(std::istream& in, const Element& element, const ColorSlots& colors,
                    TriangleMesh& mesh) {
  bool has_list = false;
  for (const Property& property : element.properties) {
    if (property.list) {
      has_list = true;
    }
  }
  if (!has_list) {
    throw std::runtime_error("PLY face element has no vertex index list");
  }
  for (int i = 0; i < element.count; ++i) {
    std::string line;
    if (!std::getline(in, line)) {
      throw std::runtime_error("PLY ended while reading faces");
    }
    std::istringstream row(strip(line));
    std::vector<std::vector<std::int64_t>> lists;
    double red = 1.0;
    double green = 1.0;
    double blue = 1.0;
    int color_bytes = 1;
    bool color_float = false;
    for (std::size_t p = 0; p < element.properties.size(); ++p) {
      const Property& property = element.properties[p];
      if (!property.list) {
        double value = 0.0;
        if (!(row >> value)) {
          throw std::runtime_error("PLY face row is missing a value");
        }
        const int index = static_cast<int>(p);
        if (index == colors.red) {
          red = value;
          color_bytes = property.size;
          color_float = property.floating;
        } else if (index == colors.green) {
          green = value;
        } else if (index == colors.blue) {
          blue = value;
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
      lists.push_back(std::move(corners));
    }
    const Eigen::Vector3f color = rgbColor(red, green, blue, color_float, color_bytes);
    for (const std::vector<std::int64_t>& corners : lists) {
      const int added = fan(mesh, corners);
      if (colors.any()) {
        pushFaceColor(mesh, added, color);
      }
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
                        const ColorSlots& colors, const UvSlots& uvs, bool big_endian,
                        TriangleMesh& mesh, std::vector<Eigen::Vector2f>& vertex_uvs) {
  int stride = 0;
  std::vector<int> offset(element.properties.size(), 0);
  for (std::size_t p = 0; p < element.properties.size(); ++p) {
    if (element.properties[p].list) {
      throw std::runtime_error("PLY vertex list properties are not supported");
    }
    offset[p] = stride;
    stride += element.properties[p].size;
  }
  std::vector<unsigned char> row(static_cast<std::size_t>(std::max(stride, 0)));
  for (int i = 0; i < element.count; ++i) {
    if (stride > 0 && !in.read(reinterpret_cast<char*>(row.data()), stride)) {
      throw std::runtime_error("PLY ended while reading vertices");
    }
    auto scalar = [&](int property) {
      const Property& field = element.properties[static_cast<std::size_t>(property)];
      return readScalar(row.data() + offset[static_cast<std::size_t>(property)], field.size, big_endian,
                        field.floating);
    };
    // Coordinates stay on the historical float read. An integer coordinate is rare, and the
    // size-4 path of readNumber is what existing binary files were checked against.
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
    if (colors.any()) {
      const Property& sample = element.properties[static_cast<std::size_t>(colors.red)];
      mesh.vertex_colors.push_back(rgbColor(scalar(colors.red), scalar(colors.green), scalar(colors.blue),
                                            sample.floating, sample.size));
    }
    if (uvs.any()) {
      vertex_uvs.emplace_back(static_cast<float>(scalar(uvs.u)), static_cast<float>(scalar(uvs.v)));
    }
  }
}

void readBinaryFaces(std::istream& in, const Element& element, const ColorSlots& colors,
                     bool big_endian, TriangleMesh& mesh) {
  bool has_list = false;
  for (const Property& property : element.properties) {
    if (property.list) {
      has_list = true;
    }
  }
  if (!has_list) {
    throw std::runtime_error("PLY face element has no vertex index list");
  }
  for (int i = 0; i < element.count; ++i) {
    std::vector<std::vector<std::int64_t>> lists;
    double red = 1.0;
    double green = 1.0;
    double blue = 1.0;
    int color_bytes = 1;
    bool color_float = false;
    for (const Property& property : element.properties) {
      if (!property.list) {
        std::vector<unsigned char> bytes(static_cast<std::size_t>(property.size));
        if (property.size > 0 && !in.read(reinterpret_cast<char*>(bytes.data()), property.size)) {
          throw std::runtime_error("PLY ended while reading faces");
        }
        const double value = readScalar(bytes.data(), property.size, big_endian, property.floating);
        const int index = static_cast<int>(&property - element.properties.data());
        if (index == colors.red) {
          red = value;
          color_bytes = property.size;
          color_float = property.floating;
        } else if (index == colors.green) {
          green = value;
        } else if (index == colors.blue) {
          blue = value;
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
      lists.push_back(std::move(corners));
    }
    const Eigen::Vector3f color = rgbColor(red, green, blue, color_float, color_bytes);
    for (const std::vector<std::int64_t>& corners : lists) {
      const int added = fan(mesh, corners);
      if (colors.any()) {
        pushFaceColor(mesh, added, color);
      }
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

void expandVertexUvs(TriangleMesh& mesh, const std::vector<Eigen::Vector2f>& vertex_uvs) {
  if (vertex_uvs.empty()) {
    return;
  }
  if (vertex_uvs.size() != mesh.vertices.size()) {
    throw std::runtime_error("PLY texture coordinates do not match the vertex list");
  }
  mesh.corner_uvs.resize(mesh.triangles.size() * 3);
  mesh.triangle_has_uv.assign(mesh.triangles.size(), 1);
  for (std::size_t triangle = 0; triangle < mesh.triangles.size(); ++triangle) {
    const Eigen::Vector3i& corners = mesh.triangles[triangle];
    mesh.corner_uvs[3 * triangle] = vertex_uvs[static_cast<std::size_t>(corners.x())];
    mesh.corner_uvs[3 * triangle + 1] = vertex_uvs[static_cast<std::size_t>(corners.y())];
    mesh.corner_uvs[3 * triangle + 2] = vertex_uvs[static_cast<std::size_t>(corners.z())];
  }
}

void finishMesh(TriangleMesh& mesh, const std::string& path) {
  if (mesh.vertices.empty() || mesh.triangles.empty()) {
    throw std::runtime_error("Mesh '" + path + "' has no triangles");
  }
  if (!mesh.vertex_colors.empty() && mesh.vertex_colors.size() != mesh.vertices.size()) {
    throw std::runtime_error("Mesh '" + path + "' has a partial vertex color list");
  }
  if (!mesh.face_colors.empty() && mesh.face_colors.size() != mesh.triangles.size()) {
    throw std::runtime_error("Mesh '" + path + "' has a partial face color list");
  }
  if (!mesh.triangle_material.empty() && mesh.triangle_material.size() != mesh.triangles.size()) {
    throw std::runtime_error("Mesh '" + path + "' has a partial material list");
  }
  if (!mesh.triangle_has_uv.empty() && mesh.triangle_has_uv.size() != mesh.triangles.size()) {
    throw std::runtime_error("Mesh '" + path + "' has a partial texture-coordinate list");
  }
  if (!mesh.corner_uvs.empty() && mesh.corner_uvs.size() != mesh.triangles.size() * 3) {
    throw std::runtime_error("Mesh '" + path + "' has a partial texture-coordinate list");
  }
  bool any_uv = false;
  for (unsigned char flag : mesh.triangle_has_uv) {
    if (flag != 0) {
      any_uv = true;
      break;
    }
  }
  if (!any_uv) {
    mesh.corner_uvs.clear();
    mesh.triangle_has_uv.clear();
  }
  bool any_material = false;
  for (int material : mesh.triangle_material) {
    if (material >= 0) {
      any_material = true;
      break;
    }
  }
  if (!any_material) {
    mesh.triangle_material.clear();
  }

  mesh.bounds_min = mesh.vertices.front().cast<double>();
  mesh.bounds_max = mesh.bounds_min;
  for (const Eigen::Vector3f& vertex : mesh.vertices) {
    if (!vertex.allFinite()) {
      throw std::runtime_error("Mesh '" + path + "' has a non-finite vertex");
    }
    const Eigen::Vector3d point = vertex.cast<double>();
    mesh.bounds_min = mesh.bounds_min.cwiseMin(point);
    mesh.bounds_max = mesh.bounds_max.cwiseMax(point);
  }
}

TriangleMesh loadPly(const std::string& path) {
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
        property.floating = isFloatType(first);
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
  std::vector<Eigen::Vector2f> vertex_uvs;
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
      const ColorSlots colors = findColors(element);
      const UvSlots uvs = findUvs(element);
      mesh.vertices.reserve(static_cast<std::size_t>(element.count));
      if (colors.any()) {
        mesh.vertex_colors.reserve(static_cast<std::size_t>(element.count));
      }
      if (uvs.any()) {
        vertex_uvs.reserve(static_cast<std::size_t>(element.count));
      }
      if (ascii) {
        readAsciiVertices(in, element, x, y, z, colors, uvs, mesh, vertex_uvs);
      } else {
        readBinaryVertices(in, element, x, y, z, colors, uvs, big_endian, mesh, vertex_uvs);
      }
    } else if (name == "face") {
      const ColorSlots colors = findColors(element);
      mesh.triangles.reserve(static_cast<std::size_t>(element.count));
      if (colors.any()) {
        mesh.face_colors.reserve(static_cast<std::size_t>(element.count));
      }
      if (ascii) {
        readAsciiFaces(in, element, colors, mesh);
      } else {
        readBinaryFaces(in, element, colors, big_endian, mesh);
      }
    } else if (ascii) {
      skipAsciiElement(in, element);
    } else {
      skipBinaryElement(in, element, big_endian);
    }
  }
  expandVertexUvs(mesh, vertex_uvs);
  finishMesh(mesh, path);
  return mesh;
}

MeshImage loadImageFile(const std::string& path) {
  int width = 0;
  int height = 0;
  int channels = 0;
  unsigned char* pixels = stbi_load(path.c_str(), &width, &height, &channels, 3);
  (void)channels;
  if (pixels == nullptr || width <= 0 || height <= 0) {
    const char* reason = stbi_failure_reason();
    stbi_image_free(pixels);
    throw std::runtime_error("Could not read texture '" + path + "': " +
                             (reason != nullptr ? reason : "unknown error"));
  }
  MeshImage image;
  image.width = width;
  image.height = height;
  image.rgb.assign(pixels, pixels + static_cast<std::size_t>(width) * static_cast<std::size_t>(height) * 3);
  stbi_image_free(pixels);
  return image;
}

int textureOptionArgs(const std::string& flag) {
  if (flag == "-mm") {
    return 2;
  }
  if (flag == "-o" || flag == "-s" || flag == "-t") {
    return 3;
  }
  if (flag == "-blendu" || flag == "-blendv" || flag == "-boost" || flag == "-texres" ||
      flag == "-clamp" || flag == "-bm" || flag == "-imfchan" || flag == "-type" ||
      flag == "-colorspace") {
    return 1;
  }
  return 0;
}

std::string mapKdFilename(const std::string& rest) {
  std::istringstream in(rest);
  std::vector<std::string> tokens;
  std::string token;
  while (in >> token) {
    tokens.push_back(token);
  }
  std::string filename;
  for (std::size_t i = 0; i < tokens.size(); ++i) {
    const std::string& item = tokens[i];
    if (!item.empty() && item.front() == '-') {
      const int args = textureOptionArgs(item);
      if (i + static_cast<std::size_t>(args) >= tokens.size()) {
        throw std::runtime_error("Texture option '" + item + "' is missing a value");
      }
      i += static_cast<std::size_t>(args);
      continue;
    }
    if (!filename.empty()) {
      filename.push_back(' ');
    }
    filename += item;
  }
  if (filename.size() >= 2 && filename.front() == '"' && filename.back() == '"') {
    filename = filename.substr(1, filename.size() - 2);
  }
  return filename;
}

void loadMtl(const std::string& path, std::vector<MeshMaterial>& materials,
             std::unordered_map<std::string, int>& names, std::vector<MeshImage>& images,
             std::unordered_map<std::string, int>& image_of_path) {
  std::ifstream in(path);
  if (!in) {
    throw std::runtime_error("Could not open material library '" + path + "'");
  }
  int current = -1;
  std::string line;
  int line_number = 0;
  while (std::getline(in, line)) {
    ++line_number;
    line = trim(stripComment(strip(line)));
    if (line.empty()) {
      continue;
    }
    std::istringstream row(line);
    std::string tag;
    row >> tag;
    const std::string where = "MTL '" + path + "' line " + std::to_string(line_number);
    if (tag == "newmtl") {
      std::string name;
      std::getline(row, name);
      name = trim(name);
      if (name.empty()) {
        throw std::runtime_error(where + ": material has no name");
      }
      const auto existing = names.find(name);
      if (existing != names.end()) {
        current = existing->second;
        materials[static_cast<std::size_t>(current)] = MeshMaterial{};
      } else {
        current = static_cast<int>(materials.size());
        names.emplace(name, current);
        materials.emplace_back();
      }
    } else if (tag == "Kd") {
      if (current < 0) {
        throw std::runtime_error(where + ": Kd appears before newmtl");
      }
      double red = 0.0;
      double green = 0.0;
      double blue = 0.0;
      if (!(row >> red >> green >> blue)) {
        throw std::runtime_error(where + ": Kd needs three numbers");
      }
      MeshMaterial& material = materials[static_cast<std::size_t>(current)];
      material.diffuse = rgbColor(red, green, blue, true, 4);
      material.has_diffuse = true;
    } else if (tag == "map_Kd") {
      if (current < 0) {
        throw std::runtime_error(where + ": map_Kd appears before newmtl");
      }
      std::string rest;
      std::getline(row, rest);
      std::string filename;
      try {
        filename = mapKdFilename(trim(rest));
      } catch (const std::runtime_error& error) {
        throw std::runtime_error(where + ": " + error.what());
      }
      if (filename.empty()) {
        throw std::runtime_error(where + ": map_Kd has no filename");
      }
      const std::string full = joinPath(parentDirectory(path), normalizeSeparators(filename));
      const auto existing = image_of_path.find(full);
      int image = -1;
      if (existing == image_of_path.end()) {
        try {
          image = static_cast<int>(images.size());
          images.push_back(loadImageFile(full));
          image_of_path.emplace(full, image);
        } catch (const std::runtime_error& error) {
          throw std::runtime_error(where + ": " + error.what());
        }
      } else {
        image = existing->second;
      }
      materials[static_cast<std::size_t>(current)].image = image;
    }
  }
}

int resolveObjIndex(int raw, int count, const std::string& where) {
  int index = -1;
  if (raw > 0) {
    index = raw - 1;
  } else if (raw < 0) {
    index = count + raw;
  } else {
    throw std::runtime_error(where + ": face index 0 is not valid");
  }
  if (index < 0 || index >= count) {
    throw std::runtime_error(where + ": face index is outside the list");
  }
  return index;
}

struct ObjCorner {
  int vertex = 0;
  int uv = -1;
};

ObjCorner parseObjCorner(const std::string& token, int vertex_count, int uv_count,
                         const std::string& where) {
  std::string fields[3];
  int field = 0;
  for (char character : token) {
    if (character == '/') {
      if (field == 2) {
        throw std::runtime_error(where + ": bad face corner '" + token + "'");
      }
      ++field;
      continue;
    }
    fields[field].push_back(character);
  }
  if (fields[0].empty()) {
    throw std::runtime_error(where + ": bad face corner '" + token + "'");
  }
  ObjCorner corner;
  try {
    corner.vertex = resolveObjIndex(std::stoi(fields[0]), vertex_count, where);
    if (!fields[1].empty()) {
      corner.uv = resolveObjIndex(std::stoi(fields[1]), uv_count, where);
    }
  } catch (const std::invalid_argument&) {
    throw std::runtime_error(where + ": bad face corner '" + token + "'");
  } catch (const std::out_of_range&) {
    throw std::runtime_error(where + ": bad face corner '" + token + "'");
  }
  return corner;
}

TriangleMesh loadObj(const std::string& path) {
  std::ifstream in(path);
  if (!in) {
    throw std::runtime_error("Could not open mesh '" + path + "'");
  }

  TriangleMesh mesh;
  std::vector<Eigen::Vector2f> uvs;
  std::vector<Eigen::Vector3f> colors;
  std::vector<char> color_present;
  std::unordered_map<std::string, int> material_names;
  std::unordered_map<std::string, int> image_of_path;
  int current_material = -1;

  std::string line;
  int line_number = 0;
  while (std::getline(in, line)) {
    ++line_number;
    line = trim(stripComment(strip(line)));
    if (line.empty()) {
      continue;
    }
    std::istringstream row(line);
    std::string tag;
    row >> tag;
    const std::string where = "OBJ '" + path + "' line " + std::to_string(line_number);
    if (tag == "v") {
      std::vector<double> numbers;
      double value = 0.0;
      while (row >> value) {
        numbers.push_back(value);
      }
      if (numbers.size() < 3 || !std::isfinite(numbers[0]) || !std::isfinite(numbers[1]) ||
          !std::isfinite(numbers[2])) {
        throw std::runtime_error(where + ": vertex needs finite x y z");
      }
      mesh.vertices.emplace_back(static_cast<float>(numbers[0]), static_cast<float>(numbers[1]),
                                 static_cast<float>(numbers[2]));
      colors.emplace_back(1.0f, 1.0f, 1.0f);
      color_present.push_back(0);
      if (numbers.size() >= 6) {
        colors.back() = rgbColor(numbers[3], numbers[4], numbers[5], true, 4);
        color_present.back() = 1;
      }
    } else if (tag == "vt") {
      double u = 0.0;
      double v = 0.0;
      if (!(row >> u >> v) || !std::isfinite(u) || !std::isfinite(v)) {
        throw std::runtime_error(where + ": texture coordinate needs finite u v");
      }
      uvs.emplace_back(static_cast<float>(u), static_cast<float>(v));
    } else if (tag == "mtllib") {
      std::string name;
      std::getline(row, name);
      name = trim(name);
      if (name.empty()) {
        throw std::runtime_error(where + ": mtllib has no filename");
      }
      loadMtl(joinPath(parentDirectory(path), normalizeSeparators(name)), mesh.materials, material_names, mesh.images,
              image_of_path);
    } else if (tag == "usemtl") {
      std::string name;
      std::getline(row, name);
      name = trim(name);
      if (name.empty()) {
        throw std::runtime_error(where + ": usemtl has no name");
      }
      const auto found = material_names.find(name);
      if (found == material_names.end()) {
        throw std::runtime_error(where + ": unknown material '" + name + "'");
      }
      current_material = found->second;
    } else if (tag == "f") {
      std::vector<ObjCorner> corners;
      std::string token;
      while (row >> token) {
        corners.push_back(parseObjCorner(token, static_cast<int>(mesh.vertices.size()),
                                         static_cast<int>(uvs.size()), where));
      }
      if (corners.size() < 3) {
        throw std::runtime_error(where + ": face needs at least 3 vertices");
      }
      const bool has_uv = corners.front().uv >= 0;
      for (const ObjCorner& corner : corners) {
        if ((corner.uv >= 0) != has_uv) {
          throw std::runtime_error(where + ": face mixes corners with and without texture coordinates");
        }
      }
      for (std::size_t i = 1; i + 1 < corners.size(); ++i) {
        addTriangle(mesh, corners[0].vertex, corners[i].vertex, corners[i + 1].vertex);
        mesh.triangle_material.push_back(current_material);
        mesh.triangle_has_uv.push_back(has_uv ? 1 : 0);
        if (has_uv) {
          mesh.corner_uvs.push_back(uvs[static_cast<std::size_t>(corners[0].uv)]);
          mesh.corner_uvs.push_back(uvs[static_cast<std::size_t>(corners[i].uv)]);
          mesh.corner_uvs.push_back(uvs[static_cast<std::size_t>(corners[i + 1].uv)]);
        } else {
          mesh.corner_uvs.emplace_back(0.0f, 0.0f);
          mesh.corner_uvs.emplace_back(0.0f, 0.0f);
          mesh.corner_uvs.emplace_back(0.0f, 0.0f);
        }
      }
    }
  }

  bool any_color = false;
  for (char flag : color_present) {
    if (flag != 0) {
      any_color = true;
      break;
    }
  }
  if (any_color) {
    mesh.vertex_colors = std::move(colors);
  }
  finishMesh(mesh, path);
  return mesh;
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

struct LocalHit {
  float t = std::numeric_limits<float>::infinity();
  float u = 0.0f;
  float v = 0.0f;
};

LocalHit hitTriangle(const Eigen::Vector3f& origin, const Eigen::Vector3f& direction,
                     const MeshTriangle& triangle) {
  constexpr float kEps = 1.0e-8f;
  LocalHit miss;
  const Eigen::Vector3f p = direction.cross(triangle.e2);
  const float det = triangle.e1.dot(p);
  if (std::abs(det) < kEps) {
    return miss;
  }
  const float inv = 1.0f / det;
  const Eigen::Vector3f tvec = origin - triangle.v0;
  const float u = tvec.dot(p) * inv;
  if (u < 0.0f || u > 1.0f) {
    return miss;
  }
  const Eigen::Vector3f q = tvec.cross(triangle.e1);
  const float v = direction.dot(q) * inv;
  if (v < 0.0f || u + v > 1.0f) {
    return miss;
  }
  const float t = triangle.e2.dot(q) * inv;
  if (!(t > 1.0e-4f)) {
    return miss;
  }
  LocalHit hit;
  hit.t = t;
  hit.u = u;
  hit.v = v;
  return hit;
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

float repeat01(float value) {
  const float wrapped = value - std::floor(value);
  return wrapped < 0.0f ? wrapped + 1.0f : wrapped;
}

int wrapIndex(int index, int size) {
  const int wrapped = index % size;
  return wrapped < 0 ? wrapped + size : wrapped;
}

Eigen::Vector3f fetchPixel(const MeshImage& image, int x, int y) {
  x = wrapIndex(x, image.width);
  y = wrapIndex(y, image.height);
  const unsigned char* pixel =
      image.rgb.data() + (static_cast<std::size_t>(y) * static_cast<std::size_t>(image.width) +
                          static_cast<std::size_t>(x)) *
                             3;
  return Eigen::Vector3f(pixel[0], pixel[1], pixel[2]) / 255.0f;
}

/// Bilinear sample. `v` grows upward, matching OBJ; the stored rows start at the top of the image.
Eigen::Vector3f sampleImage(const MeshImage& image, float u, float v) {
  u = repeat01(u);
  v = repeat01(v);
  const float x = u * static_cast<float>(image.width) - 0.5f;
  const float y = (1.0f - v) * static_cast<float>(image.height) - 0.5f;
  const int x0 = static_cast<int>(std::floor(x));
  const int y0 = static_cast<int>(std::floor(y));
  const float tx = x - static_cast<float>(x0);
  const float ty = y - static_cast<float>(y0);
  const Eigen::Vector3f c00 = fetchPixel(image, x0, y0);
  const Eigen::Vector3f c10 = fetchPixel(image, x0 + 1, y0);
  const Eigen::Vector3f c01 = fetchPixel(image, x0, y0 + 1);
  const Eigen::Vector3f c11 = fetchPixel(image, x0 + 1, y0 + 1);
  const Eigen::Vector3f row0 = c00 + (c10 - c00) * tx;
  const Eigen::Vector3f row1 = c01 + (c11 - c01) * tx;
  return row0 + (row1 - row0) * ty;
}

float reflectivityOf(const Eigen::Vector3f& rgb) { return (rgb.x() + rgb.y() + rgb.z()) / 3.0f; }

}  // namespace

bool isTriangleMeshPath(const std::string& path) {
  const std::string extension = extensionOf(path);
  return extension == ".ply" || extension == ".obj";
}

TriangleMesh loadTriangleMesh(const std::string& path) {
  const std::string extension = extensionOf(path);
  if (extension == ".obj") {
    return loadObj(path);
  }
  if (extension == ".ply") {
    return loadPly(path);
  }
  throw std::runtime_error("'" + path + "' is not a PLY or OBJ mesh");
}

int meshTextureIndex(const TriangleMesh& mesh, int triangle) {
  if (triangle < 0 || static_cast<std::size_t>(triangle) >= mesh.triangles.size()) {
    return -1;
  }
  if (mesh.triangle_has_uv.size() != mesh.triangles.size() || mesh.triangle_has_uv[static_cast<std::size_t>(triangle)] == 0) {
    return -1;
  }
  if (mesh.corner_uvs.size() != mesh.triangles.size() * 3) {
    return -1;
  }
  if (mesh.triangle_material.size() != mesh.triangles.size()) {
    return -1;
  }
  const int material = mesh.triangle_material[static_cast<std::size_t>(triangle)];
  if (material < 0 || static_cast<std::size_t>(material) >= mesh.materials.size()) {
    return -1;
  }
  const int image = mesh.materials[static_cast<std::size_t>(material)].image;
  if (image < 0 || static_cast<std::size_t>(image) >= mesh.images.size()) {
    return -1;
  }
  const MeshImage& picture = mesh.images[static_cast<std::size_t>(image)];
  const auto pixels = static_cast<std::size_t>(picture.width) * static_cast<std::size_t>(picture.height) * 3;
  if (picture.width <= 0 || picture.height <= 0 || picture.rgb.size() != pixels) {
    return -1;
  }
  return image;
}

float meshReflectivity(const TriangleMesh& mesh, int triangle, float u, float v, float fallback) {
  if (triangle < 0 || static_cast<std::size_t>(triangle) >= mesh.triangles.size()) {
    return fallback;
  }
  const int image = meshTextureIndex(mesh, triangle);
  const float weight0 = 1.0f - u - v;
  if (image >= 0) {
    const std::size_t corner = static_cast<std::size_t>(triangle) * 3;
    const Eigen::Vector2f uv = weight0 * mesh.corner_uvs[corner] + u * mesh.corner_uvs[corner + 1] +
                               v * mesh.corner_uvs[corner + 2];
    return reflectivityOf(sampleImage(mesh.images[static_cast<std::size_t>(image)], uv.x(), uv.y()));
  }
  if (mesh.face_colors.size() == mesh.triangles.size()) {
    return reflectivityOf(mesh.face_colors[static_cast<std::size_t>(triangle)]);
  }
  if (mesh.vertex_colors.size() == mesh.vertices.size()) {
    const Eigen::Vector3i& corners = mesh.triangles[static_cast<std::size_t>(triangle)];
    const Eigen::Vector3f color = weight0 * mesh.vertex_colors[static_cast<std::size_t>(corners.x())] +
                                  u * mesh.vertex_colors[static_cast<std::size_t>(corners.y())] +
                                  v * mesh.vertex_colors[static_cast<std::size_t>(corners.z())];
    return reflectivityOf(color);
  }
  if (mesh.triangle_material.size() == mesh.triangles.size()) {
    const int material = mesh.triangle_material[static_cast<std::size_t>(triangle)];
    if (material >= 0 && static_cast<std::size_t>(material) < mesh.materials.size() &&
        mesh.materials[static_cast<std::size_t>(material)].has_diffuse) {
      return reflectivityOf(mesh.materials[static_cast<std::size_t>(material)].diffuse);
    }
  }
  return fallback;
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

MeshHit castMeshRayHit(const MeshBvh& bvh, const Eigen::Vector3f& origin, const Eigen::Vector3f& direction) {
  MeshHit best;
  if (bvh.nodes.empty()) {
    return best;
  }
  int stack[128];
  int top = 0;
  stack[top++] = 0;
  while (top > 0) {
    const MeshBvh::Node& node = bvh.nodes[static_cast<std::size_t>(stack[--top])];
    if (!hitBox(origin, direction, node.bmin, node.bmax, best.distance)) {
      continue;
    }
    const bool leaf = node.left < 0 && node.count > 0;
    if (leaf) {
      for (int i = 0; i < node.count; ++i) {
        const int index = bvh.indices[static_cast<std::size_t>(node.start + i)];
        const LocalHit hit = hitTriangle(origin, direction, bvh.triangles[static_cast<std::size_t>(index)]);
        if (hit.t < best.distance) {
          best.distance = hit.t;
          best.triangle = index;
          best.u = hit.u;
          best.v = hit.v;
        }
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

float castMeshRay(const MeshBvh& bvh, const Eigen::Vector3f& origin, const Eigen::Vector3f& direction) {
  return castMeshRayHit(bvh, origin, direction).distance;
}

}  // namespace lidar_sim
