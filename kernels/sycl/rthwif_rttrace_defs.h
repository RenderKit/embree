// Copyright 2009-2021 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#pragma once
//
// Common type definitions of the ray-query shim: identical byte layout to
// the corresponding section of renderkit.ze-raytracing-support's
// rttrace/rttrace_validation.h (which the linked validation implementation
// is built against). Do not change layouts or member order here.
//

#include <cstdint>

#if defined(ZE_RAYTRACING_RT_SIMULATION)
#include "rtcore.h"
#endif

#include <sycl/sycl.hpp>

enum intel_ray_flags_t
{
  intel_ray_flags_none = 0x00,
  intel_ray_flags_force_opaque = 0x01,
  intel_ray_flags_force_non_opaque = 0x02,
  intel_ray_flags_accept_first_hit_and_end_search = 0x04,
  intel_ray_flags_skip_closest_hit_shader = 0x08,
  intel_ray_flags_cull_back_facing_triangles = 0x10,
  intel_ray_flags_cull_front_facing_triangles = 0x20,
  intel_ray_flags_cull_opaque = 0x40,
  intel_ray_flags_cull_non_opaque = 0x80,
  intel_ray_flags_skip_triangles = 0x100,
  intel_ray_flags_skip_procedural_primitives = 0x200,
};

enum intel_hit_type_t
{
  intel_hit_type_committed_hit = 0,
  intel_hit_type_potential_hit = 1,
};

enum intel_raytracing_ext_flag_t
{
  intel_raytracing_ext_flag_ray_query   = 1 << 0,
};

enum intel_candidate_type_t
{
  intel_candidate_type_triangle,
  intel_candidate_type_procedural
};

struct intel_float2
{
  float x, y;

  intel_float2() {}

  intel_float2(float x, float y)
    : x(x), y(y) {}

  intel_float2(sycl::float2 v)
    : x(v.x()), y(v.y()) {}

  operator sycl::float2() {
    return sycl::float2(x,y);
  }
};

struct intel_float3
{
  float x, y, z;

  intel_float3() {}

  intel_float3(float x, float y, float z)
    : x(x), y(y), z(z) {}

  intel_float3(sycl::float3 v)
    : x(v.x()), y(v.y()), z(v.z()) {}

  operator sycl::float3() {
    return sycl::float3(x,y,z);
  }
};

struct intel_float4x3 {
  intel_float3 vx, vy, vz, p;
};

struct intel_ray_desc_t
{
  intel_float3 origin;
  intel_float3 direction;
  float tmin;
  float tmax;
  unsigned int mask;
  intel_ray_flags_t flags;
};

// Motion-blur extension: same as intel_ray_desc_t with an added shutter time
// in the common normalized shutter domain [0,1].
struct intel_ray_mblur_desc_t
{
  intel_float3 origin;
  intel_float3 direction;
  float tmin;
  float tmax;
  unsigned int mask;
  intel_ray_flags_t flags;
  float time;
};

// opaque types
struct intel_ray_query_t {
  void* opaque0;
  void* opaque1;
  void* opaque2;
  uint32_t ctrl;
  uint32_t bvh_level;
};
typedef __attribute__((opencl_global)) struct intel_raytracing_acceleration_structure_opaque_t* intel_raytracing_acceleration_structure_t;
