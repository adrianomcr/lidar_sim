#include "gpu_scene.h"

#include <stdexcept>
#include <string>
#include <vector>

#include <cuda_runtime.h>

namespace lidar_sim {
namespace gpu_detail {
namespace {

void check(cudaError_t error, const char* what) {
  if (error != cudaSuccess) {
    throw std::runtime_error(std::string(what) + ": " + cudaGetErrorString(error));
  }
}

struct Triangle {
  float v0[3];
  float e1[3];
  float e2[3];
};

struct Node {
  float bmin[3];
  float bmax[3];
  int left;
  int right;
  int start;
  int count;
};

__device__ __forceinline__ float3 f3(const float* v) { return make_float3(v[0], v[1], v[2]); }

__device__ __forceinline__ float3 cross3(float3 a, float3 b) {
  return make_float3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
}

__device__ __forceinline__ float dot3(float3 a, float3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }

/// Column-major rotation, matching Eigen.
__device__ __forceinline__ float3 rotate(const float* m, float3 v) {
  return make_float3(m[0] * v.x + m[3] * v.y + m[6] * v.z, m[1] * v.x + m[4] * v.y + m[7] * v.z,
                     m[2] * v.x + m[5] * v.y + m[8] * v.z);
}

struct Hit {
  float t;
  float u;
  float v;
};

__device__ __forceinline__ Hit missHit() {
  Hit hit;
  hit.t = INFINITY;
  hit.u = 0.0f;
  hit.v = 0.0f;
  return hit;
}

/// `u` and `v` are the weights of e1 and e2. The weight of v0 is `1 - u - v`.
__device__ __forceinline__ Hit hitTriangle(float3 origin, float3 direction, const Triangle& triangle) {
  const float eps = 1.0e-8f;
  const float3 e1 = f3(triangle.e1);
  const float3 e2 = f3(triangle.e2);
  const float3 p = cross3(direction, e2);
  const float det = dot3(e1, p);
  if (fabsf(det) < eps) {
    return missHit();
  }
  const float inv = 1.0f / det;
  const float3 v0 = f3(triangle.v0);
  const float3 tvec = make_float3(origin.x - v0.x, origin.y - v0.y, origin.z - v0.z);
  const float u = dot3(tvec, p) * inv;
  if (u < 0.0f || u > 1.0f) {
    return missHit();
  }
  const float3 q = cross3(tvec, e1);
  const float v = dot3(direction, q) * inv;
  if (v < 0.0f || u + v > 1.0f) {
    return missHit();
  }
  const float t = dot3(e2, q) * inv;
  if (!(t > 1.0e-4f)) {
    return missHit();
  }
  Hit hit;
  hit.t = t;
  hit.u = u;
  hit.v = v;
  return hit;
}

__device__ __forceinline__ bool hitBox(float3 origin, float3 direction, const float* bmin, const float* bmax,
                                       float limit) {
  float tmin = 0.0f;
  float tmax = limit;
  const float o[3] = {origin.x, origin.y, origin.z};
  const float d[3] = {direction.x, direction.y, direction.z};
  for (int axis = 0; axis < 3; ++axis) {
    if (fabsf(d[axis]) < 1.0e-20f) {
      if (o[axis] < bmin[axis] || o[axis] > bmax[axis]) {
        return false;
      }
      continue;
    }
    const float inv = 1.0f / d[axis];
    const float t1 = (bmin[axis] - o[axis]) * inv;
    const float t2 = (bmax[axis] - o[axis]) * inv;
    tmin = fmaxf(tmin, fminf(t1, t2));
    tmax = fminf(tmax, fmaxf(t1, t2));
  }
  return tmax >= tmin;
}

__global__ void castKernel(const Triangle* triangles, const int* indices, const Node* nodes, int n_nodes,
                           const float* origins, const float* rotations, const float* directions, int n_rays,
                           int n_rings, float* ranges, float* bary_u, float* bary_v, int* hit_triangle) {
  const int index = static_cast<int>(blockIdx.x * blockDim.x + threadIdx.x);
  if (index >= n_rays || n_rings <= 0) {
    return;
  }
  const int column = index / n_rings;
  const float3 origin = make_float3(origins[3 * column], origins[3 * column + 1], origins[3 * column + 2]);
  float3 direction = rotate(rotations + 9 * column, make_float3(directions[3 * index], directions[3 * index + 1],
                                                                directions[3 * index + 2]));
  const float length2 = dot3(direction, direction);
  if (length2 > 0.0f) {
    const float inv = rsqrtf(length2);
    direction.x *= inv;
    direction.y *= inv;
    direction.z *= inv;
  }

  float best = INFINITY;
  float best_u = 0.0f;
  float best_v = 0.0f;
  int best_triangle = -1;
  int stack[96];
  int top = 0;
  stack[top++] = 0;
  while (top > 0) {
    const int node_index = stack[--top];
    if (node_index < 0 || node_index >= n_nodes) {
      continue;
    }
    const Node& node = nodes[node_index];
    if (!hitBox(origin, direction, node.bmin, node.bmax, best)) {
      continue;
    }
    if (node.left < 0 && node.count > 0) {
      for (int i = 0; i < node.count; ++i) {
        const int triangle_index = indices[node.start + i];
        const Hit hit = hitTriangle(origin, direction, triangles[triangle_index]);
        if (hit.t < best) {
          best = hit.t;
          best_u = hit.u;
          best_v = hit.v;
          best_triangle = triangle_index;
        }
      }
      continue;
    }
    if (top + 2 >= 96) {
      continue;
    }
    if (node.left >= 0) {
      stack[top++] = node.left;
    }
    if (node.right >= 0) {
      stack[top++] = node.right;
    }
  }
  ranges[index] = isfinite(best) ? best : -1.0f;
  bary_u[index] = best_u;
  bary_v[index] = best_v;
  hit_triangle[index] = best_triangle;
}

template <typename T>
void ensure(T*& buffer, int& capacity, int needed) {
  if (capacity >= needed) {
    return;
  }
  cudaFree(buffer);
  buffer = nullptr;
  capacity = 0;
  check(cudaMalloc(&buffer, sizeof(T) * static_cast<std::size_t>(needed)), "cudaMalloc");
  capacity = needed;
}

}  // namespace

struct DeviceScene {
  Triangle* triangles = nullptr;
  int* indices = nullptr;
  Node* nodes = nullptr;
  int n_nodes = 0;
  float* origins = nullptr;
  float* rotations = nullptr;
  float* directions = nullptr;
  float* ranges = nullptr;
  float* bary_u = nullptr;
  float* bary_v = nullptr;
  int* hit_triangle = nullptr;
  int origin_cap = 0;
  int rotation_cap = 0;
  int direction_cap = 0;
  int range_cap = 0;
  int bary_u_cap = 0;
  int bary_v_cap = 0;
  int hit_cap = 0;
};

bool deviceAvailable(const char*& reason) {
  int count = 0;
  const cudaError_t error = cudaGetDeviceCount(&count);
  if (error != cudaSuccess || count < 1) {
    reason = error != cudaSuccess ? "CUDA cannot see a device" : "no CUDA device is available";
    return false;
  }
  return true;
}

DeviceScene* uploadScene(const float* triangles, const int* indices, const float* bmin, const float* bmax,
                         const int* left, const int* right, const int* start, const int* count, int n_triangles,
                         int n_nodes) {
  check(cudaSetDevice(0), "cudaSetDevice");
  auto* scene = new DeviceScene();
  try {
    check(cudaMalloc(&scene->triangles, sizeof(Triangle) * static_cast<std::size_t>(n_triangles)), "cudaMalloc");
    check(cudaMemcpy(scene->triangles, triangles, sizeof(Triangle) * static_cast<std::size_t>(n_triangles),
                     cudaMemcpyHostToDevice),
          "cudaMemcpy");
    check(cudaMalloc(&scene->indices, sizeof(int) * static_cast<std::size_t>(n_triangles)), "cudaMalloc");
    check(cudaMemcpy(scene->indices, indices, sizeof(int) * static_cast<std::size_t>(n_triangles),
                     cudaMemcpyHostToDevice),
          "cudaMemcpy");
    std::vector<Node> nodes(static_cast<std::size_t>(n_nodes));
    for (int i = 0; i < n_nodes; ++i) {
      Node& node = nodes[static_cast<std::size_t>(i)];
      node.bmin[0] = bmin[3 * i];
      node.bmin[1] = bmin[3 * i + 1];
      node.bmin[2] = bmin[3 * i + 2];
      node.bmax[0] = bmax[3 * i];
      node.bmax[1] = bmax[3 * i + 1];
      node.bmax[2] = bmax[3 * i + 2];
      node.left = left[i];
      node.right = right[i];
      node.start = start[i];
      node.count = count[i];
    }
    check(cudaMalloc(&scene->nodes, sizeof(Node) * nodes.size()), "cudaMalloc");
    check(cudaMemcpy(scene->nodes, nodes.data(), sizeof(Node) * nodes.size(), cudaMemcpyHostToDevice), "cudaMemcpy");
    scene->n_nodes = n_nodes;
  } catch (...) {
    freeScene(scene);
    throw;
  }
  return scene;
}

void freeScene(DeviceScene* scene) {
  if (scene == nullptr) {
    return;
  }
  cudaSetDevice(0);
  cudaFree(scene->triangles);
  cudaFree(scene->indices);
  cudaFree(scene->nodes);
  cudaFree(scene->origins);
  cudaFree(scene->rotations);
  cudaFree(scene->directions);
  cudaFree(scene->ranges);
  cudaFree(scene->bary_u);
  cudaFree(scene->bary_v);
  cudaFree(scene->hit_triangle);
  delete scene;
}

void castScene(DeviceScene* scene, const float* origins, const float* rotations, const float* directions,
               int n_columns, int n_rings, float* ranges, float* bary_u, float* bary_v, int* hit_triangle) {
  check(cudaSetDevice(0), "cudaSetDevice");
  const int n_rays = n_columns * n_rings;
  if (n_rays <= 0 || scene->n_nodes <= 0) {
    return;
  }
  ensure(scene->origins, scene->origin_cap, n_columns * 3);
  ensure(scene->rotations, scene->rotation_cap, n_columns * 9);
  ensure(scene->directions, scene->direction_cap, n_rays * 3);
  ensure(scene->ranges, scene->range_cap, n_rays);
  ensure(scene->bary_u, scene->bary_u_cap, n_rays);
  ensure(scene->bary_v, scene->bary_v_cap, n_rays);
  ensure(scene->hit_triangle, scene->hit_cap, n_rays);
  check(cudaMemcpy(scene->origins, origins, sizeof(float) * static_cast<std::size_t>(n_columns * 3),
                   cudaMemcpyHostToDevice),
        "cudaMemcpy");
  check(cudaMemcpy(scene->rotations, rotations, sizeof(float) * static_cast<std::size_t>(n_columns * 9),
                   cudaMemcpyHostToDevice),
        "cudaMemcpy");
  check(cudaMemcpy(scene->directions, directions, sizeof(float) * static_cast<std::size_t>(n_rays * 3),
                   cudaMemcpyHostToDevice),
        "cudaMemcpy");

  const int threads = 128;
  const int blocks = (n_rays + threads - 1) / threads;
  castKernel<<<blocks, threads>>>(scene->triangles, scene->indices, scene->nodes, scene->n_nodes, scene->origins,
                                  scene->rotations, scene->directions, n_rays, n_rings, scene->ranges, scene->bary_u,
                                  scene->bary_v, scene->hit_triangle);
  check(cudaGetLastError(), "mesh cast");
  check(cudaDeviceSynchronize(), "mesh cast");
  check(cudaMemcpy(ranges, scene->ranges, sizeof(float) * static_cast<std::size_t>(n_rays), cudaMemcpyDeviceToHost),
        "cudaMemcpy");
  check(cudaMemcpy(bary_u, scene->bary_u, sizeof(float) * static_cast<std::size_t>(n_rays), cudaMemcpyDeviceToHost),
        "cudaMemcpy");
  check(cudaMemcpy(bary_v, scene->bary_v, sizeof(float) * static_cast<std::size_t>(n_rays), cudaMemcpyDeviceToHost),
        "cudaMemcpy");
  check(cudaMemcpy(hit_triangle, scene->hit_triangle, sizeof(int) * static_cast<std::size_t>(n_rays),
                   cudaMemcpyDeviceToHost),
        "cudaMemcpy");
}

}  // namespace gpu_detail
}  // namespace lidar_sim
