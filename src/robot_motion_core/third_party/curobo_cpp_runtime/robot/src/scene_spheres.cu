// SPDX-License-Identifier: Apache-2.0
#include "scene_runtime.h"
#include "cuda_check.h"
#include <cuda_runtime.h>

namespace curobo::robot::detail {
namespace {
__device__ float3 cross(float3 a, float3 b) {
  return make_float3(a.y*b.z-a.z*b.y, a.z*b.x-a.x*b.z, a.x*b.y-a.y*b.x);
}

// Transform a world sphere center using the Scene's packed inverse pose (xyz, wxyz).
__device__ float3 local_center(const float* pose, float4 sphere) {
  float3 v = make_float3(sphere.x, sphere.y, sphere.z);
  float3 u = make_float3(pose[4], pose[5], pose[6]);
  float3 uv = cross(u, v);
  float3 uuv = cross(u, uv);
  return make_float3(v.x + pose[0] + 2*(pose[3]*uv.x + uuv.x),
                     v.y + pose[1] + 2*(pose[3]*uv.y + uuv.y),
                     v.z + pose[2] + 2*(pose[3]*uv.z + uuv.z));
}

__device__ bool hits(const ObstacleDeviceView& view, ObstacleType type, float4 sphere, int slot) {
  const int count = *reinterpret_cast<const int*>(view.count);
  const int end = slot < 0 ? count : slot + 1;
  for (int i = slot < 0 ? 0 : slot; i < end; ++i) {
    if (!reinterpret_cast<const uint8_t*>(view.enabled)[i]) continue;
    const float* p = reinterpret_cast<const float*>(view.params) + i * view.param_stride;
    float3 d = local_center(reinterpret_cast<const float*>(view.inverse_poses) + i * 8, sphere);
    float radius = sphere.w;
    if (type == ObstacleType::CUBOID) {
      d.x = fmaxf(fabsf(d.x) - p[0]*0.5f, 0);
      d.y = fmaxf(fabsf(d.y) - p[1]*0.5f, 0);
      d.z = fmaxf(fabsf(d.z) - p[2]*0.5f, 0);
    } else if (type == ObstacleType::CYLINDER) {
      d.x = fmaxf(hypotf(d.x, d.y) - p[0], 0);
      d.y = 0;
      d.z = fmaxf(fabsf(d.z) - p[1]*0.5f, 0);
    } else {
      d.x -= p[0]; d.y -= p[1]; d.z -= p[2];
      float t = fminf(p[6], fmaxf(0, d.x*p[3] + d.y*p[4] + d.z*p[5]));
      d.x -= t*p[3]; d.y -= t*p[4]; d.z -= t*p[5];
      radius += p[7];
    }
    if (d.x*d.x + d.y*d.y + d.z*d.z <= radius*radius) return true;
  }
  return false;
}

__global__ void query(SceneDeviceView scene, const float4* spheres, size_t count, int* result, ObstacleType type, int slot) {
  const size_t i = static_cast<size_t>(blockIdx.x) * blockDim.x + threadIdx.x;
  if (i >= count) return;
  const float4 sphere = spheres[i];
  if (((slot < 0 || type == ObstacleType::CUBOID) && hits(scene.cuboids, ObstacleType::CUBOID, sphere, slot)) ||
      ((slot < 0 || type == ObstacleType::CAPSULE || type == ObstacleType::SPHERE) &&
       hits(scene.capsules, ObstacleType::CAPSULE, sphere, slot)) ||
      ((slot < 0 || type == ObstacleType::CYLINDER) && hits(scene.cylinders, ObstacleType::CYLINDER, sphere, slot)))
    atomicExch(result, 1);
}
}  // namespace

void launch_scene_sphere_query(SceneDeviceView view, const void* spheres, int count, void* result, ObstacleType type, int slot) {
  query<<<1 + (count - 1)/128, 128>>>(view, static_cast<const float4*>(spheres),
                                      count, static_cast<int*>(result), type, slot);
  CRR_CUDA_CHECK(cudaGetLastError());
}
}  // namespace curobo::robot::detail
