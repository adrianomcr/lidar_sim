#ifndef LIDAR_SIM_TRIANGLE_MESH_H
#define LIDAR_SIM_TRIANGLE_MESH_H

#include <string>
#include <vector>

#include <Eigen/Geometry>

namespace lidar_sim {

/// Triangle mesh in world coordinates, loaded from a PLY file.
struct TriangleMesh {
  std::vector<Eigen::Vector3f> vertices;
  std::vector<Eigen::Vector3i> triangles;
  Eigen::Vector3d bounds_min = Eigen::Vector3d::Zero();
  Eigen::Vector3d bounds_max = Eigen::Vector3d::Zero();
};

/// True when `path` ends in `.ply`, ignoring case.
bool isTriangleMeshPath(const std::string& path);

/// Reads an ASCII or binary PLY triangle mesh.
///
/// Vertex properties other than x, y, z are ignored. Faces with more than three vertices are
/// fanned into triangles. Quads are the usual case.
/// @throws std::runtime_error when the file is missing, not a PLY, or has no triangles.
TriangleMesh loadTriangleMesh(const std::string& path);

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

/// Median-split BVH. The root is `nodes[0]`.
MeshBvh buildMeshBvh(const TriangleMesh& mesh);

/// Distance to the closest triangle, or infinity when the ray misses.
/// `direction` need not be a unit vector; the distance is in units of that vector.
float castMeshRay(const MeshBvh& bvh, const Eigen::Vector3f& origin, const Eigen::Vector3f& direction);

}  // namespace lidar_sim

#endif  // LIDAR_SIM_TRIANGLE_MESH_H
