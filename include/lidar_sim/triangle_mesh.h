#ifndef LIDAR_SIM_TRIANGLE_MESH_H
#define LIDAR_SIM_TRIANGLE_MESH_H

#include <limits>
#include <string>
#include <vector>

#include <Eigen/Geometry>

namespace lidar_sim {

/// RGB image used by a mesh material. Pixels are tightly packed, 3 bytes each, top row first.
struct MeshImage {
  int width = 0;
  int height = 0;
  std::vector<unsigned char> rgb;
};

/// Diffuse color and optional texture. `image` indexes `TriangleMesh::images`, or is -1.
struct MeshMaterial {
  Eigen::Vector3f diffuse = Eigen::Vector3f::Ones();
  bool has_diffuse = false;
  int image = -1;
};

/// Triangle mesh in world coordinates, loaded from a PLY or OBJ file.
struct TriangleMesh {
  std::vector<Eigen::Vector3f> vertices;
  std::vector<Eigen::Vector3i> triangles;
  /// Per-vertex RGB in [0, 1]. Empty when the file has no vertex color.
  std::vector<Eigen::Vector3f> vertex_colors;
  /// Per-triangle RGB in [0, 1]. Empty when the file has no face color.
  std::vector<Eigen::Vector3f> face_colors;
  /// Three texture coordinates per triangle, in the corner order of `triangles`.
  /// Empty when no triangle has texture coordinates.
  std::vector<Eigen::Vector2f> corner_uvs;
  /// 1 when that triangle's `corner_uvs` were in the file. Empty when none were.
  std::vector<unsigned char> triangle_has_uv;
  /// Material of each triangle, or -1. Empty when the file names no material.
  std::vector<int> triangle_material;
  std::vector<MeshMaterial> materials;
  std::vector<MeshImage> images;
  Eigen::Vector3d bounds_min = Eigen::Vector3d::Zero();
  Eigen::Vector3d bounds_max = Eigen::Vector3d::Zero();
};

/// True when `path` ends in `.ply` or `.obj`, ignoring case.
bool isTriangleMeshPath(const std::string& path);

/// Reads a triangle mesh from PLY (ASCII or binary) or Wavefront OBJ.
///
/// PLY keeps vertex and face colors (`red`/`green`/`blue`, `r`/`g`/`b`, or `diffuse_red` and
/// the same for green and blue) and vertex texture coordinates (`u`/`v` or `s`/`t`). An OBJ
/// file may name an MTL file. `Kd` is the diffuse color and `map_Kd` is a texture image,
/// resolved next to the MTL file. PNG, JPEG, BMP, TGA and PPM are read. Faces with more than
/// three vertices are fanned into triangles.
/// @throws std::runtime_error when the file is missing, not a supported mesh, or has no triangles.
TriangleMesh loadTriangleMesh(const std::string& path);

/// Image index sampled on this triangle, or -1 when the triangle is not textured.
int meshTextureIndex(const TriangleMesh& mesh, int triangle);

/// Closest hit. `triangle` is -1 on a miss. `u` and `v` are the Möller–Trumbore weights of the
/// second and third corners; the first corner's weight is `1 - u - v`.
struct MeshHit {
  float distance = std::numeric_limits<float>::infinity();
  int triangle = -1;
  float u = 0.0f;
  float v = 0.0f;
};

/// Surface reflectivity ρ of one hit.
///
/// A texture sample wins, then the face color, then the interpolated vertex color, then the
/// material diffuse color. RGB becomes `(R + G + B) / 3`. `fallback` is used when the triangle
/// has none of those, and when `triangle` is out of range.
float meshReflectivity(const TriangleMesh& mesh, int triangle, float u, float v, float fallback);

/// One precomputed triangle: vertices are `v0`, `v0 + e1` and `v0 + e2`.
struct MeshTriangle {
  Eigen::Vector3f v0 = Eigen::Vector3f::Zero();
  Eigen::Vector3f e1 = Eigen::Vector3f::Zero();
  Eigen::Vector3f e2 = Eigen::Vector3f::Zero();
};

/// Bounding-volume hierarchy over a triangle mesh. Built on the CPU and traversed on the CPU
/// or, by GpuMeshScanner, on the GPU. Leaf nodes hold a range of `indices`.
struct MeshBvh {
  struct Node {
    Eigen::Vector3f bmin = Eigen::Vector3f::Zero();
    Eigen::Vector3f bmax = Eigen::Vector3f::Zero();
    int left = -1;
    int right = -1;
    int start = 0;
    int count = 0;
  };

  std::vector<MeshTriangle> triangles;
  std::vector<int> indices;
  std::vector<Node> nodes;
};

/// Median-split BVH. The root is `nodes[0]`. Triangle `i` here is `mesh.triangles[i]`.
MeshBvh buildMeshBvh(const TriangleMesh& mesh);

/// Distance to the closest triangle, or infinity when the ray misses.
/// `direction` need not be a unit vector; the distance is in units of that vector.
float castMeshRay(const MeshBvh& bvh, const Eigen::Vector3f& origin, const Eigen::Vector3f& direction);

/// Closest hit, including the triangle and its barycentric weights. See `MeshHit`.
MeshHit castMeshRayHit(const MeshBvh& bvh, const Eigen::Vector3f& origin,
                       const Eigen::Vector3f& direction);

}  // namespace lidar_sim

#endif  // LIDAR_SIM_TRIANGLE_MESH_H
