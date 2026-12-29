#ifndef LIDAR_SIM_GPU_SCENE_H
#define LIDAR_SIM_GPU_SCENE_H

namespace lidar_sim {
namespace gpu_detail {

struct DeviceScene;

/// False, with a short reason, when no CUDA device can be used.
bool deviceAvailable(const char*& reason);

/// Copies a BVH to the device. The arrays are the fields of MeshBvh, packed tightly.
DeviceScene* uploadScene(const float* triangles, const int* indices, const float* bmin, const float* bmax,
                         const int* left, const int* right, const int* start, const int* count, int n_triangles,
                         int n_nodes);

void freeScene(DeviceScene* scene);

/// One hit per ray. Ray `i` leaves `origins[column]` along `rotations[column] * directions[i]`,
/// with `column = i / n_rings`. Distances are in direction units; a miss is negative and
/// `hit_triangle` is -1. `bary_u` and `bary_v` are the weights of the second and third corners.
void castScene(DeviceScene* scene, const float* origins, const float* rotations, const float* directions,
               int n_columns, int n_rings, float* ranges, float* bary_u, float* bary_v, int* hit_triangle);

}  // namespace gpu_detail
}  // namespace lidar_sim

#endif  // LIDAR_SIM_GPU_SCENE_H
