// Copyright 2009-2021 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#pragma once

#if !defined(EMBREE_SYCL_RT_VALIDATION_API)

#include <rttrace/rttrace.h>

#else
//
// Ray-query shim matching the ze-raytracing-support validation/simulation
// ABI (struct-based intel_ray_query_t passed by reference, C++-mangled
// SYCL_EXTERNAL symbols bound at device-link time against
// libembree_rthwif_sycl from the renderkit.ze-raytracing-support tree —
// used only when EMBREE_SYCL_RT_VALIDATION_API is enabled).
//

#include <cstdint>

#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wdeprecated-declarations"
#pragma clang diagnostic ignored "-W#pragma-messages"

#include <sycl/sycl.hpp>

#pragma clang diagnostic pop
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wreturn-type-c-linkage"

#include "rthwif_rttrace_defs.h"

#ifdef __SYCL_DEVICE_ONLY__

// check supported ray tracing features
SYCL_EXTERNAL intel_raytracing_ext_flag_t intel_get_raytracing_ext_flag();

// initializes a ray query
SYCL_EXTERNAL intel_ray_query_t intel_ray_query_init(
  intel_ray_desc_t ray,
  intel_raytracing_acceleration_structure_t accel
);

// setup for instance traversal using a transformed ray and bottom-level AS
SYCL_EXTERNAL void intel_ray_query_forward_ray(
  intel_ray_query_t& query,
  intel_ray_desc_t ray,
  intel_raytracing_acceleration_structure_t accel
);

// motion blur (XE3+): same as intel_ray_query_init but takes the shutter time
// via the mblur ray descriptor
SYCL_EXTERNAL intel_ray_query_t intel_ray_query_init_mblur(
  intel_ray_mblur_desc_t ray,
  intel_raytracing_acceleration_structure_t accel
);

// motion blur flavor of instance traversal
SYCL_EXTERNAL void intel_ray_query_forward_ray_mblur(
  intel_ray_query_t& query,
  intel_ray_mblur_desc_t ray,
  intel_raytracing_acceleration_structure_t accel
);

// read back the shutter time of the currently traversed ray at the given
// bvh level (0 for non-mblur builds)
SYCL_EXTERNAL float intel_get_ray_time( intel_ray_query_t& query, unsigned int bvh_level );

// commit the potential hit
SYCL_EXTERNAL void intel_ray_query_commit_potential_hit(
  intel_ray_query_t& query
);

// commit the potential hit and override hit distance and UVs
SYCL_EXTERNAL void intel_ray_query_commit_potential_hit_override(
  intel_ray_query_t& query,
  float override_hit_distance,
  intel_float2 override_uv
);

// start traversal of a ray query
SYCL_EXTERNAL void intel_ray_query_start_traversal( intel_ray_query_t& query );

// synchronize rayquery execution.  If a ray was dispatched, 
//  This must be called prior to calling any of the accessors below.
SYCL_EXTERNAL void intel_ray_query_sync( intel_ray_query_t& query );

// signal that a ray query will not be used further.  This is the moral equaivalent of a delete
// this function does an implicit sync
SYCL_EXTERNAL void intel_ray_query_abandon( intel_ray_query_t& query );

// read hit information during shader execution
SYCL_EXTERNAL unsigned int intel_get_hit_bvh_level( intel_ray_query_t& query, intel_hit_type_t hit_type );
SYCL_EXTERNAL float intel_get_hit_distance( intel_ray_query_t& query, intel_hit_type_t hit_type );
SYCL_EXTERNAL intel_float2 intel_get_hit_barycentrics( intel_ray_query_t& query, intel_hit_type_t hit_type );
SYCL_EXTERNAL bool intel_get_hit_front_face( intel_ray_query_t& query, intel_hit_type_t hit_type );
SYCL_EXTERNAL unsigned int intel_get_hit_geometry_id( intel_ray_query_t& query, intel_hit_type_t hit_type );
SYCL_EXTERNAL unsigned int intel_get_hit_primitive_id( intel_ray_query_t& query, intel_hit_type_t hit_type );
SYCL_EXTERNAL unsigned int intel_get_hit_triangle_primitive_id( intel_ray_query_t& query, intel_hit_type_t hit_type );  // fast path for quad leaves
SYCL_EXTERNAL unsigned int intel_get_hit_procedural_primitive_id( intel_ray_query_t& query, intel_hit_type_t hit_type ); // fast path for procedural leaves
SYCL_EXTERNAL unsigned int intel_get_hit_instance_id( intel_ray_query_t& query, intel_hit_type_t hit_type );
SYCL_EXTERNAL unsigned int intel_get_hit_instance_user_id( intel_ray_query_t& query, intel_hit_type_t hit_type );
SYCL_EXTERNAL intel_float4x3 intel_get_hit_world_to_object( intel_ray_query_t& query, intel_hit_type_t hit_type );
SYCL_EXTERNAL intel_float4x3 intel_get_hit_object_to_world( intel_ray_query_t& query, intel_hit_type_t hit_type );

// fetch triangle vertices for a hit
SYCL_EXTERNAL void intel_get_hit_triangle_vertices( intel_ray_query_t& query, intel_float3 vertices_out[3], intel_hit_type_t hit_type );

// fetch the interpolated triangle vertices of a motion-blur hit at the given
// ray time (FIXME: the validation implementation is a stub for now)
SYCL_EXTERNAL void intel_get_hit_triangle_vertices_mblur( intel_ray_query_t& query, intel_float3 vertices_out[3], intel_hit_type_t hit_type, float time );

// Read ray-data. This is used to read transformed rays produced by HW instancing pipeline
// during any-hit or intersection shader execution.
SYCL_EXTERNAL intel_float3 intel_get_ray_origin( intel_ray_query_t& query, unsigned int bvh_level );
SYCL_EXTERNAL intel_float3 intel_get_ray_direction( intel_ray_query_t& query, unsigned int bvh_level );
SYCL_EXTERNAL float intel_get_ray_tmin( intel_ray_query_t& query, unsigned int bvh_level );
SYCL_EXTERNAL intel_ray_flags_t intel_get_ray_flags( intel_ray_query_t& query, unsigned int bvh_level );
SYCL_EXTERNAL unsigned int intel_get_ray_mask( intel_ray_query_t& query, unsigned int bvh_level );

SYCL_EXTERNAL intel_candidate_type_t intel_get_hit_candidate( intel_ray_query_t& query, intel_hit_type_t hit_type );

// test whether traversal has terminated.  If false, the ray has reached
//  a procedural leaf or a non-opaque triangle leaf, and requires shader processing
SYCL_EXTERNAL bool intel_is_traversal_done( intel_ray_query_t& query );

// if traversal is done one can test for the presence of a committed hit to either invoke miss or closest hit shader
SYCL_EXTERNAL bool intel_has_committed_hit( intel_ray_query_t& query );

#else

inline intel_raytracing_ext_flag_t intel_get_raytracing_ext_flag() {
  return intel_raytracing_ext_flag_ray_query;
}

inline intel_ray_query_t intel_ray_query_init(
  intel_ray_desc_t ray,
  intel_raytracing_acceleration_structure_t accel
  ) { return intel_ray_query_t{}; }

inline void intel_ray_query_forward_ray(
  intel_ray_query_t& query,
  intel_ray_desc_t ray,
  intel_raytracing_acceleration_structure_t accel
) {}

inline intel_ray_query_t intel_ray_query_init_mblur( intel_ray_mblur_desc_t ray, intel_raytracing_acceleration_structure_t accel ) { return intel_ray_query_t{}; }
inline void intel_ray_query_forward_ray_mblur( intel_ray_query_t& query, intel_ray_mblur_desc_t ray, intel_raytracing_acceleration_structure_t accel ) {}
inline float intel_get_ray_time( intel_ray_query_t& query, unsigned int bvh_level ) { return 0.0f; }

inline void intel_ray_query_commit_potential_hit( intel_ray_query_t& query ) {}
inline void intel_ray_query_commit_potential_hit_override( intel_ray_query_t& query, float override_hit_distance, intel_float2 override_uv ) {}
inline void intel_ray_query_start_traversal( intel_ray_query_t& query ) {}
inline void intel_ray_query_sync( intel_ray_query_t& query ) {}
inline void intel_ray_query_abandon( intel_ray_query_t& query ) {}

inline unsigned int intel_get_hit_bvh_level( intel_ray_query_t& query, intel_hit_type_t hit_type ) { return 0; }
inline float intel_get_hit_distance( intel_ray_query_t& query, intel_hit_type_t hit_type ) { return 0.0f; }
inline intel_float2 intel_get_hit_barycentrics( intel_ray_query_t& query, intel_hit_type_t hit_type ) { return { 0,0 }; }
inline bool intel_get_hit_front_face( intel_ray_query_t& query, intel_hit_type_t hit_type ) { return false; }
inline unsigned int intel_get_hit_geometry_id( intel_ray_query_t& query, intel_hit_type_t hit_type ) { return 0; }
inline unsigned int intel_get_hit_primitive_id( intel_ray_query_t& query, intel_hit_type_t hit_type ) { return 0; }
inline unsigned int intel_get_hit_triangle_primitive_id( intel_ray_query_t& query, intel_hit_type_t hit_type ) { return 0; }
inline unsigned int intel_get_hit_procedural_primitive_id( intel_ray_query_t& query, intel_hit_type_t hit_type ) { return 0; }
inline unsigned int intel_get_hit_instance_id( intel_ray_query_t& query, intel_hit_type_t hit_type ) { return 0; }
inline unsigned int intel_get_hit_instance_user_id( intel_ray_query_t& query, intel_hit_type_t hit_type ) { return 0; }
inline intel_float4x3 intel_get_hit_world_to_object( intel_ray_query_t& query, intel_hit_type_t hit_type ) { return { {0,0,0}, {0,0,0}, {0,0,0}, {0,0,0} }; }
inline intel_float4x3 intel_get_hit_object_to_world( intel_ray_query_t& query, intel_hit_type_t hit_type ) { return { {0,0,0}, {0,0,0}, {0,0,0}, {0,0,0} }; }
inline void intel_get_hit_triangle_vertices( intel_ray_query_t& query, intel_float3 vertices_out[3], intel_hit_type_t hit_type ) {}
inline void intel_get_hit_triangle_vertices_mblur( intel_ray_query_t& query, intel_float3 vertices_out[3], intel_hit_type_t hit_type, float time ) {}
inline intel_float3 intel_get_ray_origin( intel_ray_query_t& query, unsigned int bvh_level ) { return { 0,0,0 }; }
inline intel_float3 intel_get_ray_direction( intel_ray_query_t& query, unsigned int bvh_level ) { return { 0,0,0 }; }
inline float intel_get_ray_tmin( intel_ray_query_t& query, unsigned int bvh_level ) { return 0.0f; }
inline intel_ray_flags_t intel_get_ray_flags( intel_ray_query_t& query, unsigned int bvh_level ) { return intel_ray_flags_none; }
inline unsigned int intel_get_ray_mask( intel_ray_query_t& query, unsigned int bvh_level ) { return 0; }
inline intel_candidate_type_t intel_get_hit_candidate( intel_ray_query_t& query, intel_hit_type_t hit_type ) { return intel_candidate_type_triangle; }
inline bool intel_is_traversal_done( intel_ray_query_t& query ) { return false; }
inline bool intel_has_committed_hit( intel_ray_query_t& query ) { return false; }

#endif

#pragma clang diagnostic pop

#endif
