#ifndef LIDAR_SIM_VIEWER_SCENE_MESH_H
#define LIDAR_SIM_VIEWER_SCENE_MESH_H

#include <vector>

#include <Eigen/Core>

#include "lidar_sim/triangle_mesh.h"
#include "lidar_sim/world_file.h"

namespace lidar_sim {

/// One textured draw. Vertices are px, py, pz, nx, ny, nz, u, v.
/// `rgb` is width * height * 3, top row first, the same order as MeshImage.
struct TexturedSurface {
  std::vector<float> vertices;
  std::vector<unsigned int> indices;
  int width = 0;
  int height = 0;
  std::vector<unsigned char> rgb;
};

/// Triangle meshes used to draw a world file.
///
/// Untextured vertices are packed as px, py, pz, nx, ny, nz, r, g, b. Planes are separate because
/// the viewer draws them translucent: a closed hangar would otherwise hide the sensor and the
/// points inside. Textured triangles are split out so each image can be bound on its own.
struct SceneMesh {
  std::vector<float> opaque_vertices;
  std::vector<unsigned int> opaque_indices;
  std::vector<float> plane_vertices;
  std::vector<unsigned int> plane_indices;
  std::vector<TexturedSurface> textured;
  Eigen::Vector3d bounds_min = Eigen::Vector3d::Zero();
  Eigen::Vector3d bounds_max = Eigen::Vector3d::Zero();

  std::size_t opaqueVertexCount() const { return opaque_vertices.size() / 9; }
  std::size_t planeVertexCount() const { return plane_vertices.size() / 9; }
};

/// Tessellates the objects of a world file, as returned by loadWorldSpec.
///
/// Planes, cylinders and cones are infinite in the simulation. Here a plane is the part of it that
/// covers the rest of the scene, clipped by its plane constraints, and a cylinder or cone is cut
/// to the scene bounds along its axis (constraints still remove the hidden part). The result is a
/// picture of the surfaces the rays can hit, not an extra solid.
SceneMesh buildSceneMesh(const std::vector<PrimitiveSpec>& objects);

/// Flat-shaded triangles of a PLY or OBJ mesh. Vertex colors, face colors, material colors and
/// textures are kept. A triangle with none of those uses the neutral mesh color.
SceneMesh buildSceneMesh(const TriangleMesh& mesh);

}  // namespace lidar_sim

#endif  // LIDAR_SIM_VIEWER_SCENE_MESH_H
