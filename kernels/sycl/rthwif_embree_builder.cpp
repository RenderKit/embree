// Copyright 2009-2021 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#if !defined(_CRT_SECURE_NO_WARNINGS)
#define _CRT_SECURE_NO_WARNINGS
#endif

#include "rthwif_embree.h"
#include "rthwif_embree_builder.h"
#include "rthwif_motion_capabilities.h"
#include "../common/scene.h"
#include "../common/accelset.h"
#include "../builders/primrefgen.h"
#include "../level_zero/ze_wrapper.h"
#include "ze_rtas_motion_blur_ext.h"

namespace embree
{
  using namespace embree::isa;

  enum Flags : uint32_t {
    NONE,
    DEPTH_TEST_LESS_EQUAL = 1 << 0  // when set we use <= for depth test, otherwise <
  };

  static void align(size_t& ofs, size_t alignment) {
    ofs = (ofs+(alignment-1))&(-alignment);
  }

  struct DispatchGlobals
  {
    uint64_t rtMemBasePtr;               // base address of the allocated stack memory
    uint64_t callStackHandlerKSP;        // this is the KSP of the continuation handler that is invoked by BTD when the read KSP is 0
    uint32_t asyncStackSize;             // async-RT stack size in 64 byte blocks
    uint32_t numDSSRTStacks : 16;        // number of stacks per DSS
    uint32_t syncRayQueryCount : 4;      // number of ray queries in the sync-RT stack: 0-15 mapped to: 1-16
    unsigned _reserved_mbz : 12;
    uint32_t maxBVHLevels;               // the maximal number of supported instancing levels (0->8, 1->1, 2->2, ...)
    Flags flags;                         // per context control flags

    static inline size_t GetDispatchGlobalsSize()
    {
      size_t maxBVHLevels = RTC_MAX_INSTANCE_LEVEL_COUNT+1;
      size_t rtstack_bytes = (64+maxBVHLevels*(64+32)+63)&-64;
      size_t num_rtstacks = 1<<17; // this is sufficiently large also for PVC
      size_t dispatchGlobalSize = 128+num_rtstacks*rtstack_bytes;
      return dispatchGlobalSize;
    }
  };

  void* zeRTASInit(sycl::device device, sycl::context context)
  {
    if (ZeWrapper::init() != ZE_RESULT_SUCCESS)
      return nullptr;

#if defined(EMBREE_SYCL_ALLOC_DISPATCH_GLOBALS)

    size_t dispatchGlobalSize = DispatchGlobals::GetDispatchGlobalsSize();
    void* dispatchGlobalsPtr = rthwifAllocAccelBuffer(nullptr,dispatchGlobalSize,device,context,sycl::usm::alloc::shared);
    memset(dispatchGlobalsPtr, 0, dispatchGlobalSize);

    DispatchGlobals* dg = (DispatchGlobals*) dispatchGlobalsPtr;
    /* the hardware requires the RT-stack base to be 256-byte aligned; the
     * default dispatch-globals size (128 + N*rtstack_bytes with 64-byte
     * aligned rtstack_bytes) only guarantees 128 alignment */
    dg->rtMemBasePtr = ((uint64_t) dispatchGlobalsPtr + dispatchGlobalSize + 255) & ~(uint64_t)255;
    dg->callStackHandlerKSP = 0;
    dg->asyncStackSize = 0;
    dg->numDSSRTStacks = 0;
    dg->syncRayQueryCount = 0;
    dg->_reserved_mbz = 0;
    dg->maxBVHLevels = RTC_MAX_INSTANCE_LEVEL_COUNT+1;
    dg->flags = DEPTH_TEST_LESS_EQUAL;

    return dispatchGlobalsPtr;

#else

    return nullptr;

#endif
  }

  void rthwifCleanup(Device* embree_device, void* dispatchGlobalsPtr, sycl::context context)
  {
#if defined(EMBREE_SYCL_ALLOC_DISPATCH_GLOBALS)
    size_t dispatchGlobalSize = DispatchGlobals::GetDispatchGlobalsSize();
    rthwifFreeAccelBuffer(embree_device, dispatchGlobalsPtr, dispatchGlobalSize, context);
#endif
  }

  int rthwifIsSYCLDeviceSupported(const sycl::device& sycl_device)
  {
    if (ZeWrapper::init() != ZE_RESULT_SUCCESS)
      return -1;

    /* check if ray tracing extension is available */
    sycl::platform platform = sycl_device.get_platform();

    // check if backend is level zero before attempting the cast below. otherwise
    // the sycl::get_native call will throw an exception which will pollute
    // Embree's error handling (it will be stored as thread error).
    if (platform.get_backend() != sycl::backend::ext_oneapi_level_zero)
      return -1;

    ze_driver_handle_t hDriver = sycl::get_native<sycl::backend::ext_oneapi_level_zero>(platform);
    
    uint32_t count = 0;
    std::vector<ze_driver_extension_properties_t> extensions;
    ze_result_t result = ZeWrapper::zeDriverGetExtensionProperties(hDriver,&count,extensions.data());
    if (result != ZE_RESULT_SUCCESS) return -1;
    
    extensions.resize(count);
    result = ZeWrapper::zeDriverGetExtensionProperties(hDriver,&count,extensions.data());
    if (result != ZE_RESULT_SUCCESS) return -1;
    
    bool ze_extension_ray_tracing = false;
    bool ze_rtas_builder = false;
    for (uint32_t i=0; i<extensions.size(); i++)
    {
      //std::cout << extensions[i].name << " version " << extensions[i].version << std::endl;
      
      if (strncmp(ZE_RAYTRACING_EXT_NAME,extensions[i].name,sizeof(extensions[i].name)) == 0)
        ze_extension_ray_tracing = true;
      
      if (strncmp(ZE_RTAS_EXT_NAME,extensions[i].name,sizeof(extensions[i].name)) == 0)
        ze_rtas_builder = true;
    }
    if (!ze_extension_ray_tracing)
      return -1;

    if (!ze_rtas_builder)
      return -1;

    /* check if ray queries are supported */
    ze_device_handle_t hDevice = sycl::get_native<sycl::backend::ext_oneapi_level_zero>(sycl_device);
    
    /* check if ray tracing hardware is supported */
    ze_device_raytracing_ext_properties_t raytracing_properties;
    memset(&raytracing_properties,0,sizeof(raytracing_properties));
    raytracing_properties.stype = ZE_STRUCTURE_TYPE_DEVICE_RAYTRACING_EXT_PROPERTIES;
    raytracing_properties.pNext = nullptr;
    
    ze_device_module_properties_t module_properties;
    memset(&module_properties,0,sizeof(module_properties));
    module_properties.stype = ZE_STRUCTURE_TYPE_DEVICE_MODULE_PROPERTIES;
    module_properties.pNext = &raytracing_properties;
    
    result = ZeWrapper::zeDeviceGetModuleProperties(hDevice, &module_properties);
    if (result != ZE_RESULT_SUCCESS) return -1;
    
    const bool rayQuerySupported = raytracing_properties.flags & ZE_DEVICE_RAYTRACING_EXT_FLAG_RAYQUERY;
    if (!rayQuerySupported)
      return -1;

    return sycl_device.get_info<sycl::info::device::max_compute_units>();
  }

  const bool isPVC(const ze_device_handle_t hDevice)
  {
    ze_device_properties_t device_props{ ZE_STRUCTURE_TYPE_DEVICE_PROPERTIES };
    ze_result_t status = ZeWrapper::zeDeviceGetProperties(hDevice, &device_props);
    if (status != ZE_RESULT_SUCCESS)
      throw_RTCError(RTC_ERROR_UNKNOWN, "zeDeviceGetProperties properties failed");

    /* check for Intel vendor */
    const uint32_t vendor_id = device_props.vendorId;
    const uint32_t device_id = device_props.deviceId;
    if (vendor_id != 0x8086) return false;

    /* PVC */
    const bool pvc =
      (0x0BD5 <= device_id && device_id <= 0x0BDB) ||
      (device_id == 0x0B69) ||
      (device_id == 0x0B6E) ||
      (device_id == 0x0BD4);

    return pvc;
  }

  void* rthwifAllocAccelBuffer(Device* embree_device, size_t bytes, sycl::device device, sycl::context context, sycl::usm::alloc alloc_type)
  {
    ze_context_handle_t hContext = sycl::get_native<sycl::backend::ext_oneapi_level_zero>(context);
    ze_device_handle_t  hDevice  = sycl::get_native<sycl::backend::ext_oneapi_level_zero>(device);

    ze_rtas_device_ext_properties_t rtasProp = { ZE_STRUCTURE_TYPE_RTAS_DEVICE_EXT_PROPERTIES };
    ze_device_properties_t devProp = { ZE_STRUCTURE_TYPE_DEVICE_PROPERTIES, &rtasProp };
    ze_result_t err = ZeWrapper::zeDeviceGetProperties(hDevice, &devProp );
    if (err != ZE_RESULT_SUCCESS)
      throw_RTCError(RTC_ERROR_UNKNOWN, "zeDeviceGetProperties properties failed");

    ze_raytracing_mem_alloc_ext_desc_t rt_desc;
    rt_desc.stype = ZE_STRUCTURE_TYPE_RAYTRACING_MEM_ALLOC_EXT_DESC;
    rt_desc.pNext = nullptr;
    rt_desc.flags = 0;

    ze_relaxed_allocation_limits_exp_desc_t relaxed;
    relaxed.stype = ZE_STRUCTURE_TYPE_RELAXED_ALLOCATION_LIMITS_EXP_DESC;
    relaxed.pNext = &rt_desc;
    relaxed.flags = ZE_RELAXED_ALLOCATION_LIMITS_EXP_FLAG_MAX_SIZE;
    
    bool hasRelaxedAllocationLimits = false;
    if (embree_device) {
      DeviceGPU* gpu_device = dynamic_cast<DeviceGPU*>(embree_device);
      if (gpu_device)
        hasRelaxedAllocationLimits = gpu_device->relaxedAllocationLimitsSupported();
    }

    ze_memory_compression_hints_ext_desc_t compressed;
    compressed.stype = ZE_STRUCTURE_TYPE_MEMORY_COMPRESSION_HINTS_EXT_DESC;
    compressed.pNext = hasRelaxedAllocationLimits ? (void*) &relaxed : (void*) &rt_desc;
    compressed.flags = ZE_MEMORY_COMPRESSION_HINTS_EXT_FLAG_UNCOMPRESSED;

    ze_device_mem_alloc_desc_t device_desc;
    device_desc.stype = ZE_STRUCTURE_TYPE_DEVICE_MEM_ALLOC_DESC;
    device_desc.pNext = &compressed;
    device_desc.flags = ZE_DEVICE_MEM_ALLOC_FLAG_BIAS_CACHED;
    device_desc.ordinal = 0;

    ze_host_mem_alloc_desc_t host_desc;
    host_desc.stype = ZE_STRUCTURE_TYPE_HOST_MEM_ALLOC_DESC;
    host_desc.pNext = nullptr;
    host_desc.flags = ZE_HOST_MEM_ALLOC_FLAG_BIAS_CACHED;

    void* ptr = nullptr;

    if (embree_device) embree_device->memoryMonitor(bytes,false);

    if (alloc_type == sycl::usm::alloc::device && isPVC(hDevice)) {
      // This is Workaround for PVC.
      // There is existing bug on PVC which prevents us from allocating RTAS memory on device
      // so we fallback to shared allocation for device USM allocations.
      alloc_type = sycl::usm::alloc::shared;
    }

    ze_result_t result;
    switch (alloc_type) {
      case sycl::usm::alloc::host:
        result = ZeWrapper::zeMemAllocHost(hContext,&host_desc,bytes,rtasProp.rtasBufferAlignment,&ptr);
        break;
      case sycl::usm::alloc::device:
        result = ZeWrapper::zeMemAllocDevice(hContext,&device_desc,bytes,rtasProp.rtasBufferAlignment,hDevice,&ptr);
        break;
      case sycl::usm::alloc::shared:
        result = ZeWrapper::zeMemAllocShared(hContext,&device_desc,&host_desc,bytes,rtasProp.rtasBufferAlignment,hDevice,&ptr);
        break;
      default:
        throw_RTCError(RTC_ERROR_UNKNOWN, "sycl::usm::alloc type unknown in rthwifAllocAccelBuffer");
    }

    if (result != ZE_RESULT_SUCCESS)
      throw_RTCError(RTC_ERROR_OUT_OF_MEMORY,"rtas memory allocation failed");

    return ptr;
  }

  void rthwifFreeAccelBuffer(Device* embree_device, void* ptr, size_t bytes, sycl::context context)
  {
    if (ptr == nullptr) return;
    ze_context_handle_t hContext = sycl::get_native<sycl::backend::ext_oneapi_level_zero>(context);
    if (embree_device) embree_device->memoryMonitor(-bytes,false);
    ze_result_t result = ZeWrapper::zeMemFree(hContext,ptr);
    if (result != ZE_RESULT_SUCCESS)
      throw_RTCError(RTC_ERROR_OUT_OF_MEMORY,"rtas memory free failed");
  }

  struct GEOMETRY_INSTANCE_DESC : ze_rtas_builder_instance_geometry_info_ext_t
  {
    ze_rtas_transform_float3x4_aligned_column_major_ext_t xfmdata;
  };

  struct GEOMETRY_TYPE
  {
    GEOMETRY_TYPE(ze_rtas_builder_geometry_type_ext_t type, size_t extraBytes = 0)
      : type(type), extraBytes(extraBytes) {}
    
    ze_rtas_builder_packed_geometry_type_ext_t type;
    size_t extraBytes;
  };

  size_t sizeof_RTHWIF_GEOMETRY(GEOMETRY_TYPE type)
  {
    switch (type.type) {
    case ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_TRIANGLES  : return sizeof(ze_rtas_builder_triangles_geometry_info_ext_t)+type.extraBytes;
    case ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_QUADS      : return sizeof(ze_rtas_builder_quads_geometry_info_ext_t)+type.extraBytes;
    case ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_TRIANGLES_MOTION_BLUR: return sizeof(ze_rtas_builder_triangles_motion_blur_geometry_info_ext_t)+type.extraBytes;
    case ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_QUADS_MOTION_BLUR    : return sizeof(ze_rtas_builder_quads_motion_blur_geometry_info_ext_t)+type.extraBytes;
    case ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_PROCEDURAL: return sizeof(ze_rtas_builder_procedural_geometry_info_ext_t)+type.extraBytes;
    case ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_PROCEDURAL_MOTION_BLUR: return sizeof(ze_rtas_builder_procedural_motion_blur_geometry_info_ext_t);
    case ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_INSTANCE  : return sizeof(ze_rtas_builder_instance_geometry_info_ext_t)+type.extraBytes;
    default: assert(false); return 0;
    }
  }

  size_t alignof_RTHWIF_GEOMETRY(GEOMETRY_TYPE type)
  {
    switch (type.type) {
    case ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_TRIANGLES  : return alignof(ze_rtas_builder_triangles_geometry_info_ext_t);
    case ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_QUADS      : return alignof(ze_rtas_builder_quads_geometry_info_ext_t);
    case ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_TRIANGLES_MOTION_BLUR: return alignof(ze_rtas_builder_triangles_motion_blur_geometry_info_ext_t);
    case ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_QUADS_MOTION_BLUR    : return alignof(ze_rtas_builder_quads_motion_blur_geometry_info_ext_t);
    case ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_PROCEDURAL: return alignof(ze_rtas_builder_procedural_geometry_info_ext_t);
    case ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_PROCEDURAL_MOTION_BLUR: return alignof(ze_rtas_builder_procedural_motion_blur_geometry_info_ext_t);
    case ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_INSTANCE  : return alignof(ze_rtas_builder_instance_geometry_info_ext_t);
    default: assert(false); return 0;
    }
  }

  ze_rtas_builder_geometry_ext_flags_t getGeometryFlags(Scene* scene, Geometry* geom)
  {
    /* invoke any hit callback when Embree filter functions are present */
    ze_rtas_builder_geometry_ext_flags_t gflags = 0;
    if (geom->hasArgumentFilterFunctions() || geom->hasGeometryFilterFunctions())
      gflags = ZE_RTAS_BUILDER_GEOMETRY_EXT_FLAG_NON_OPAQUE;
    
#if defined(EMBREE_RAY_MASK)
    /* invoke any hit callback when high mask bits are enabled */
    if (geom->mask & 0xFFFFFF80)
      gflags = ZE_RTAS_BUILDER_GEOMETRY_EXT_FLAG_NON_OPAQUE;
#endif
    
    return gflags;
  }

  void createGeometryDesc(ze_rtas_builder_triangles_geometry_info_ext_t* out, Scene* scene, TriangleMesh* geom)
  {
    memset(out,0,sizeof(ze_rtas_builder_triangles_geometry_info_ext_t));
    out->geometryType = ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_TRIANGLES;
    out->geometryFlags = getGeometryFlags(scene,geom);
    out->geometryMask = mask32_to_mask8(geom->mask);
    out->triangleFormat = ZE_RTAS_BUILDER_INPUT_DATA_FORMAT_EXT_TRIANGLE_INDICES_UINT32;
    out->vertexFormat = ZE_RTAS_BUILDER_INPUT_DATA_FORMAT_EXT_FLOAT3;
    out->pTriangleBuffer = (ze_rtas_triangle_indices_uint32_ext_t*) geom->triangles.getPtr();
    out->triangleCount = geom->triangles.size();
    out->triangleStride = geom->triangles.getStride();
    out->pVertexBuffer = (ze_rtas_float3_ext_t*) geom->vertices0.getPtr();
    out->vertexCount = geom->vertices0.size();
    out->vertexStride = geom->vertices0.getStride();
  }

  void createGeometryDesc(ze_rtas_builder_quads_geometry_info_ext_t* out, Scene* scene, QuadMesh* geom)
  {
    memset(out,0,sizeof(ze_rtas_builder_quads_geometry_info_ext_t));
    out->geometryType = ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_QUADS;
    out->geometryFlags = getGeometryFlags(scene,geom);
    out->geometryMask = mask32_to_mask8(geom->mask);
    out->quadFormat = ZE_RTAS_BUILDER_INPUT_DATA_FORMAT_EXT_QUAD_INDICES_UINT32;
    out->vertexFormat = ZE_RTAS_BUILDER_INPUT_DATA_FORMAT_EXT_FLOAT3;
    out->pQuadBuffer = (ze_rtas_quad_indices_uint32_ext_t*) geom->quads.getPtr();
    out->quadCount = geom->quads.size();
    out->quadStride = geom->quads.getStride();
    out->pVertexBuffer = (ze_rtas_float3_ext_t*) geom->vertices0.getPtr();
    out->vertexCount = geom->vertices0.size();
    out->vertexStride = geom->vertices0.getStride();
  }

  static void getProceduralBounds(Geometry* geom, const BBox1f& time_range, uint32_t first,
                                  uint32_t count, ze_rtas_aabb_ext_t* boundsOut)
  {
    for (uint32_t i=0; i<count; i++)
    {
      const uint32_t primID = first+i;
      PrimRef prim;
      range<size_t> r(primID);
      size_t k = 0;
      uint32_t geomID = 0;

      PrimInfo pinfo = empty;
      if (geom->numTimeSegments() > 0) {
        // A zero-width motion interval is inactive and cannot be interpolated.
        if (geom->time_range.lower < geom->time_range.upper) {
          const BBox1f overlap = BBox1f::intersect(geom->time_range, time_range);
          // A point intersection needs a nonzero interval for linear bounds.
          const BBox1f& boundsRange = overlap.lower == overlap.upper ? geom->time_range : time_range;
          pinfo = geom->createPrimRefArrayMB(&prim,boundsRange,r,k,geomID);
        }
      }
      else {
        pinfo = geom->createPrimRefArray(&prim,r,k,geomID);
      }

      /* invalid primitive */
      if (pinfo.size() == 0) {
        boundsOut[i].lower.x = pos_inf;
        boundsOut[i].lower.y = pos_inf;
        boundsOut[i].lower.z = pos_inf;
        boundsOut[i].upper.x = neg_inf;
        boundsOut[i].upper.y = neg_inf;
        boundsOut[i].upper.z = neg_inf;
      }
      else
      {
        BBox3fa bounds = prim.bounds();
        boundsOut[i].lower.x = bounds.lower.x;
        boundsOut[i].lower.y = bounds.lower.y;
        boundsOut[i].lower.z = bounds.lower.z;
        boundsOut[i].upper.x = bounds.upper.x;
        boundsOut[i].upper.y = bounds.upper.y;
        boundsOut[i].upper.z = bounds.upper.z;
      }
    }
  }

  void getProceduralAABB(ze_rtas_geometry_aabbs_ext_cb_params_t* params)
  {
    assert(params->stype == ZE_STRUCTURE_TYPE_RTAS_GEOMETRY_AABBS_EXT_CB_PARAMS);
    getProceduralBounds(static_cast<Geometry*>(params->pGeomUserPtr),
                        *static_cast<const BBox1f*>(params->pBuildUserPtr),
                        params->primID, params->primIDCount, params->pBoundsOut);
  }

  ze_result_t getProceduralMotionAABB(ze_rtas_geometry_motion_blur_aabbs_ext_cb_params_t* params)
  {
    if (params->stype != ZE_STRUCTURE_TYPE_RTAS_GEOMETRY_MOTION_BLUR_AABBS_EXT_CB_PARAMS ||
        params->pNext || !params->pBoundsOut) {
      return ZE_RESULT_ERROR_INVALID_ARGUMENT;
    }
    auto* geom = static_cast<Geometry*>(params->pGeomUserPtr);
    if (!geom || params->keyframeStart > geom->numTimeSteps ||
        params->keyframeCount > geom->numTimeSteps - params->keyframeStart) {
      return ZE_RESULT_ERROR_INVALID_ARGUMENT;
    }
    const uint32_t last = uint32_t(geom->numTimeSteps - 1);
    auto keyTime = [&](uint32_t i) {
      if (i == 0) {
        return geom->time_range.lower;
      }
      if (i == last) {
        return geom->time_range.upper;
      }
      return float(double(geom->time_range.lower) +
                   (double(geom->time_range.upper) - geom->time_range.lower) * i / last);
    };
    for (uint32_t p = 0; p < params->primIDCount; ++p) {
      ze_rtas_aabb_ext_t swept;
      getProceduralBounds(geom, geom->time_range, params->primID + p, 1, &swept);
      for (uint32_t k = 0; k < params->keyframeCount; ++k) {
        params->pBoundsOut[k * params->primIDCount + p] = swept;
      }
      if (swept.lower.x != float(pos_inf) && geom->getType() == Geometry::GTY_USER_GEOMETRY) {
        const auto* user = static_cast<const AccelSet*>(geom);
        for (uint32_t k = 0; k < params->keyframeCount; ++k) {
          const BBox3fa b = user->bounds(params->primID + p, params->keyframeStart + k);
          params->pBoundsOut[k * params->primIDCount + p] =
            {{b.lower.x,b.lower.y,b.lower.z},{b.upper.x,b.upper.y,b.upper.z}};
        }
        continue;
      }
      const bool quaternionInstance =
        (geom->getTypeMask() & Geometry::MTY_INSTANCE) &&
        geom->gsubtype == AccelSet::GTY_SUBTYPE_INSTANCE_QUATERNION;
      if (swept.lower.x == float(pos_inf) ||
          (!(geom->getTypeMask() & Geometry::MTY_CURVES) && !quaternionInstance) ||
          !params->keyframeCount) {
        continue;
      }
      const uint32_t first = params->keyframeStart;
      const uint32_t end = first + params->keyframeCount;
      for (uint32_t k = 0; k < params->keyframeCount; ++k) {
        auto& b = params->pBoundsOut[k * params->primIDCount + p];
        b = {{pos_inf,pos_inf,pos_inf},{neg_inf,neg_inf,neg_inf}};
      }
      // Merge the endpoints of both adjacent segments into each shared keyframe.
      for (uint32_t segment = first ? first - 1 : 0; segment < std::min(last, end); ++segment) {
        const LBBox3fa bounds = geom->vlinearBounds(params->primID + p,
                                                   BBox1f(keyTime(segment), keyTime(segment + 1)));
        const BBox3fa endpoints[2] = {bounds.bounds0, bounds.bounds1};
        for (uint32_t e = 0; e < 2; ++e) {
          const uint32_t frame = segment + e;
          if (frame < first || frame >= end) {
            continue;
          }
          auto& dst = params->pBoundsOut[(frame - first) * params->primIDCount + p];
          const BBox3fa& b = endpoints[e];
          dst.lower.x = std::min(dst.lower.x, b.lower.x);
          dst.lower.y = std::min(dst.lower.y, b.lower.y);
          dst.lower.z = std::min(dst.lower.z, b.lower.z);
          dst.upper.x = std::max(dst.upper.x, b.upper.x);
          dst.upper.y = std::max(dst.upper.y, b.upper.y);
          dst.upper.z = std::max(dst.upper.z, b.upper.z);
        }
      }
    }
    return ZE_RESULT_SUCCESS;
  }

  static uint32_t proceduralPrimitiveCount(const Geometry* geom)
  {
    if (auto* mesh = dynamic_cast<const GridMesh*>(geom)) {
      return mesh->getNumTotalQuads();
    }
    return geom->size();
  }

  void createGeometryDescProcedural(ze_rtas_builder_procedural_geometry_info_ext_t* out, Scene* scene, Geometry* geom)
  {
    memset(out,0,sizeof(ze_rtas_builder_procedural_geometry_info_ext_t));
    out->geometryType = ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_PROCEDURAL;
    out->geometryFlags = 0;
    out->geometryMask = mask32_to_mask8(geom->mask);
    out->primCount = proceduralPrimitiveCount(geom);
    out->pfnGetBoundsCb = getProceduralAABB;
    out->pGeomUserPtr = geom;
  }
  
  void createGeometryDesc(GEOMETRY_INSTANCE_DESC* out, Scene* scene, Instance* geom)
  {
    assert(geom->gsubtype == AccelSet::GTY_SUBTYPE_INSTANCE_QUATERNION);
    memset(out,0,sizeof(GEOMETRY_INSTANCE_DESC));
    out->geometryType = ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_INSTANCE;
    out->instanceFlags = 0;
    out->geometryMask = mask32_to_mask8(geom->mask);
    out->instanceUserID = 0;
    const AffineSpace3fa local2world = geom->getLocal2World();
    out->transformFormat = ZE_RTAS_BUILDER_INPUT_DATA_FORMAT_EXT_FLOAT3X4_ALIGNED_COLUMN_MAJOR;
    out->pTransform = (float*) &out->xfmdata;
    out->pBounds = (ze_rtas_aabb_ext_t*) &dynamic_cast<Scene*>(geom->object)->accelBuffer.getBounds();
    out->xfmdata = *(ze_rtas_transform_float3x4_aligned_column_major_ext_t*) &local2world;
    out->pAccelerationStructure = dynamic_cast<Scene*>(geom->object)->accelBuffer.getAccelBufferDeviceData(0);
  }

  void createGeometryDesc(ze_rtas_builder_instance_geometry_info_ext_t* out, Scene* scene, Instance* geom)
  {
    assert(geom->gsubtype == AccelSet::GTY_SUBTYPE_DEFAULT);
    memset(out,0,sizeof(ze_rtas_builder_instance_geometry_info_ext_t));
    out->geometryType = ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_INSTANCE;
    out->instanceFlags = 0;
    out->geometryMask = mask32_to_mask8(geom->mask);
    out->instanceUserID = 0;
    out->transformFormat = ZE_RTAS_BUILDER_INPUT_DATA_FORMAT_EXT_FLOAT3X4_ALIGNED_COLUMN_MAJOR;
    out->pTransform = (float*) &geom->local2world[0];
    out->pBounds = (ze_rtas_aabb_ext_t*) &dynamic_cast<Scene*>(geom->object)->accelBuffer.getBounds();
    out->pAccelerationStructure = dynamic_cast<Scene*>(geom->object)->accelBuffer.getAccelBufferDeviceData(0);
  }

  void createGeometryDescMBlur(char* out, Scene* scene, TriangleMesh* geom, size_t numTimeSteps,
                               const ze_rtas_builder_motion_keyframes_ext_desc_t* motion)
  {
    ze_rtas_builder_triangles_motion_blur_geometry_info_ext_t* mout = (ze_rtas_builder_triangles_motion_blur_geometry_info_ext_t*)out;
    memset(out,0,sizeof(*mout)+numTimeSteps*sizeof(void*));
    mout->geometryType = ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_TRIANGLES_MOTION_BLUR;
    mout->geometryFlags = getGeometryFlags(scene,geom);
    mout->geometryMask = mask32_to_mask8(geom->mask);
    mout->triangleFormat = ZE_RTAS_BUILDER_INPUT_DATA_FORMAT_EXT_TRIANGLE_INDICES_UINT32;
    mout->vertexFormat = ZE_RTAS_BUILDER_INPUT_DATA_FORMAT_EXT_FLOAT3;
    mout->pTriangleBuffer = (ze_rtas_triangle_indices_uint32_ext_t*) geom->triangles.getPtr();
    mout->triangleCount = geom->triangles.size();
    mout->triangleStride = geom->triangles.getStride();
    mout->vertexCount = geom->vertices0.size();
    mout->vertexStride = geom->vertices0.getStride();
    mout->pMotion = motion;
    const void** vbs = (const void**) (mout+1);
    for (size_t i=0; i<numTimeSteps; i++) {
      vbs[i] = geom->vertices[i].getPtr();
    }
    mout->ppVertexBuffers = vbs;
  }

  void createGeometryDescMBlur(char* out, Scene* scene, QuadMesh* geom, size_t numTimeSteps,
                               const ze_rtas_builder_motion_keyframes_ext_desc_t* motion)
  {
    ze_rtas_builder_quads_motion_blur_geometry_info_ext_t* mout = (ze_rtas_builder_quads_motion_blur_geometry_info_ext_t*)out;
    memset(out,0,sizeof(*mout)+numTimeSteps*sizeof(void*));
    mout->geometryType = ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_QUADS_MOTION_BLUR;
    mout->geometryFlags = getGeometryFlags(scene,geom);
    mout->geometryMask = mask32_to_mask8(geom->mask);
    mout->quadFormat = ZE_RTAS_BUILDER_INPUT_DATA_FORMAT_EXT_QUAD_INDICES_UINT32;
    mout->vertexFormat = ZE_RTAS_BUILDER_INPUT_DATA_FORMAT_EXT_FLOAT3;
    mout->pQuadBuffer = (ze_rtas_quad_indices_uint32_ext_t*) geom->quads.getPtr();
    mout->quadCount = geom->quads.size();
    mout->quadStride = geom->quads.getStride();
    mout->vertexCount = geom->vertices0.size();
    mout->vertexStride = geom->vertices0.getStride();
    mout->pMotion = motion;
    const void** vbs = (const void**) (mout+1);
    for (size_t i=0; i<numTimeSteps; i++) {
      vbs[i] = geom->vertices[i].getPtr();
    }
    mout->ppVertexBuffers = vbs;
  }

  void createGeometryDesc(char* out, Scene* scene, Geometry* geom, GEOMETRY_TYPE type,
                          const ze_rtas_builder_motion_keyframes_ext_desc_t* motion)
  {
    switch (type.type) {
    case ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_TRIANGLES  : return createGeometryDesc((ze_rtas_builder_triangles_geometry_info_ext_t*)out,scene,dynamic_cast<TriangleMesh*>(geom));
    case ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_QUADS      : return createGeometryDesc((ze_rtas_builder_quads_geometry_info_ext_t*)out,scene,dynamic_cast<QuadMesh*>(geom));
    case ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_TRIANGLES_MOTION_BLUR: return createGeometryDescMBlur(out,scene,dynamic_cast<TriangleMesh*>(geom),geom->numTimeSteps,motion);
    case ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_QUADS_MOTION_BLUR    : return createGeometryDescMBlur(out,scene,dynamic_cast<QuadMesh*>(geom),geom->numTimeSteps,motion);
    case ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_PROCEDURAL: return createGeometryDescProcedural((ze_rtas_builder_procedural_geometry_info_ext_t*)out,scene,geom);
    case ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_PROCEDURAL_MOTION_BLUR: {
      auto* desc = reinterpret_cast<ze_rtas_builder_procedural_motion_blur_geometry_info_ext_t*>(out);
      *desc = {};
      desc->geometryType = ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_PROCEDURAL_MOTION_BLUR;
      desc->geometryFlags = ZE_RTAS_BUILDER_GEOMETRY_EXT_FLAG_NON_OPAQUE;
      desc->geometryMask = mask32_to_mask8(geom->mask);
      desc->primCount = proceduralPrimitiveCount(geom);
      desc->pfnGetBoundsCb = getProceduralMotionAABB;
      desc->pGeomUserPtr = geom;
      desc->pMotion = motion;
      return;
    }
    case ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_INSTANCE:
      if (type.extraBytes) return createGeometryDesc((GEOMETRY_INSTANCE_DESC*)out,scene,dynamic_cast<Instance*>(geom));
      else                 return createGeometryDesc((ze_rtas_builder_instance_geometry_info_ext_t*)out,scene,dynamic_cast<Instance*>(geom));
    default: assert(false);
    }
  }

  ze_rtas_builder_build_quality_hint_ext_t convertBuildQuality(RTCBuildQuality quality_flags)
  {
    switch (quality_flags) {
    case RTC_BUILD_QUALITY_LOW    : return ZE_RTAS_BUILDER_BUILD_QUALITY_HINT_EXT_LOW;
    case RTC_BUILD_QUALITY_MEDIUM : return ZE_RTAS_BUILDER_BUILD_QUALITY_HINT_EXT_MEDIUM;
    case RTC_BUILD_QUALITY_HIGH   : return ZE_RTAS_BUILDER_BUILD_QUALITY_HINT_EXT_HIGH;
    case RTC_BUILD_QUALITY_REFIT  : return ZE_RTAS_BUILDER_BUILD_QUALITY_HINT_EXT_LOW;
    default                       : return ZE_RTAS_BUILDER_BUILD_QUALITY_HINT_EXT_MEDIUM;
    }
  }

  ze_rtas_builder_build_op_ext_flags_t convertBuildFlags(RTCSceneFlags scene_flags, RTCBuildQuality quality_flags)
  {
    ze_rtas_builder_build_op_ext_flags_t result = 0;
    if (scene_flags & RTC_SCENE_FLAG_COMPACT) result |= ZE_RTAS_BUILDER_BUILD_OP_EXT_FLAG_COMPACT;

    /* only in high quality build mode spatial splits are allowed in Embree */
    if (quality_flags != RTC_BUILD_QUALITY_HIGH)
      result |= ZE_RTAS_BUILDER_BUILD_OP_EXT_FLAG_NO_DUPLICATE_ANYHIT_INVOCATION;

    return result;
  }  

  std::tuple<BBox3f, size_t, bool> rthwifBuild(Scene* scene, AccelBufferData& accel)
  {
    DeviceGPU* gpuDevice = dynamic_cast<DeviceGPU*>(scene->device);
    if (gpuDevice == nullptr) throw std::runtime_error("internal error");

    if (scene->size() > 0x00FFFFFF)
      throw_RTCError(RTC_ERROR_INVALID_ARGUMENT, "too many geometries inside scene");
    
    sycl::device device = gpuDevice->getGPUDevice();
    ze_device_handle_t hDevice = sycl::get_native<sycl::backend::ext_oneapi_level_zero>(device);
    sycl::platform platform = device.get_platform();
    ze_driver_handle_t hDriver = sycl::get_native<sycl::backend::ext_oneapi_level_zero>(platform);

    ze_rtas_device_ext_properties_t rtasProp = { ZE_STRUCTURE_TYPE_RTAS_DEVICE_EXT_PROPERTIES };
    ze_device_properties_t devProp = { ZE_STRUCTURE_TYPE_DEVICE_PROPERTIES, &rtasProp };
    ze_result_t err = ZeWrapper::zeDeviceGetProperties(hDevice, &devProp);
    if (err != ZE_RESULT_SUCCESS)
      throw_RTCError(RTC_ERROR_UNKNOWN, "zeDeviceGetProperties properties failed");

    bool hasMovingGeometry = false;
    for (size_t geomID = 0; geomID < scene->size(); ++geomID) {
      Geometry* geom = scene->get(geomID);
      if (geom && geom->numTimeSteps > 1) {
        hasMovingGeometry = true;
        break;
      }
    }

    bool hardwareMotion = false;
    if (hasMovingGeometry) {
      err = probeHardwareMotion(rtasProp.rtasFormat,
        [&](const ze_rtas_builder_ext_desc_t* desc, ze_rtas_builder_ext_handle_t* builder) {
          return ZeWrapper::zeRTASBuilderCreateExt(hDriver, desc, builder);
        },
        [&](ze_rtas_builder_ext_handle_t builder) {
          return ZeWrapper::zeRTASBuilderDestroyExt(builder);
        }, hardwareMotion);
      if (err != ZE_RESULT_SUCCESS) {
        throw_RTCError(RTC_ERROR_UNKNOWN, "motion builder capability probe failed: " + std::to_string(unsigned(err)));
      }
    }

    bool instancedMotionBlur = false;
    auto getType = [&](unsigned int geomID) -> GEOMETRY_TYPE
    {
      /* Motion vertex-buffer pointers are appended after the public descriptor. */
      Geometry* geom = scene->get(geomID);
      if (geom->getType() == Geometry::GTY_INSTANCE_CHEAP ||
          geom->getType() == Geometry::GTY_INSTANCE_EXPENSIVE) {
        Scene* object = (Scene*) ((Instance*)geom)->object;
        instancedMotionBlur |= object->accelBuffer.hasMotionBlur();
      }
      if (hardwareMotion && geom->numTimeSteps > 1)
      {
        switch (geom->getType()) {
        case Geometry::GTY_TRIANGLE_MESH:
          return GEOMETRY_TYPE(ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_TRIANGLES_MOTION_BLUR, geom->numTimeSteps*sizeof(void*));
        case Geometry::GTY_QUAD_MESH:
          return GEOMETRY_TYPE(ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_QUADS_MOTION_BLUR, geom->numTimeSteps*sizeof(void*));
        case Geometry::GTY_INSTANCE_CHEAP:
        case Geometry::GTY_INSTANCE_EXPENSIVE:
          if (geom->gsubtype == AccelSet::GTY_SUBTYPE_INSTANCE_QUATERNION &&
              std::isfinite(geom->time_range.lower) && std::isfinite(geom->time_range.upper) &&
              geom->time_range.lower <= geom->time_range.upper) {
            return ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_PROCEDURAL_MOTION_BLUR;
          }
          break;
        case Geometry::GTY_INSTANCE_ARRAY:
          break;
        default:
          if (geom->getType() != Geometry::GTY_SUBDIV_MESH &&
              std::isfinite(geom->time_range.lower) && std::isfinite(geom->time_range.upper) &&
              geom->time_range.lower <= geom->time_range.upper) {
            return ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_PROCEDURAL_MOTION_BLUR;
          }
          break;
        }
      }

      /* no HW support for remaining MB geometry types yet */
      if (geom->numTimeSegments() > 0) {
        return ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_PROCEDURAL;
      }

      switch (geom->getType()) {
      case Geometry::GTY_FLAT_LINEAR_CURVE    : return ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_PROCEDURAL; break;
      case Geometry::GTY_ROUND_LINEAR_CURVE   : return ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_PROCEDURAL; break;
      case Geometry::GTY_ORIENTED_LINEAR_CURVE: return ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_PROCEDURAL; break;
      case Geometry::GTY_CONE_LINEAR_CURVE    : return ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_PROCEDURAL; break;
      
      case Geometry::GTY_FLAT_BEZIER_CURVE    : return ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_PROCEDURAL; break;
      case Geometry::GTY_ROUND_BEZIER_CURVE   : return ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_PROCEDURAL; break;
      case Geometry::GTY_ORIENTED_BEZIER_CURVE: return ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_PROCEDURAL; break;
      
      case Geometry::GTY_FLAT_BSPLINE_CURVE    : return ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_PROCEDURAL; break;
      case Geometry::GTY_ROUND_BSPLINE_CURVE   : return ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_PROCEDURAL; break;
      case Geometry::GTY_ORIENTED_BSPLINE_CURVE: return ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_PROCEDURAL; break;
      
      case Geometry::GTY_FLAT_HERMITE_CURVE    : return ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_PROCEDURAL; break;
      case Geometry::GTY_ROUND_HERMITE_CURVE   : return ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_PROCEDURAL; break;
      case Geometry::GTY_ORIENTED_HERMITE_CURVE: return ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_PROCEDURAL; break;
      
      case Geometry::GTY_FLAT_CATMULL_ROM_CURVE    : return ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_PROCEDURAL; break;
      case Geometry::GTY_ROUND_CATMULL_ROM_CURVE   : return ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_PROCEDURAL; break;
      case Geometry::GTY_ORIENTED_CATMULL_ROM_CURVE: return ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_PROCEDURAL; break;
      
      case Geometry::GTY_TRIANGLE_MESH: return ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_TRIANGLES; break;
      case Geometry::GTY_QUAD_MESH    : return ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_QUADS; break;
      case Geometry::GTY_GRID_MESH    : return ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_PROCEDURAL; break;
      case Geometry::GTY_SUBDIV_MESH  : assert(false); return ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_PROCEDURAL; break;
      
      case Geometry::GTY_SPHERE_POINT       : return ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_PROCEDURAL; break;
      case Geometry::GTY_DISC_POINT         : return ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_PROCEDURAL; break;
      case Geometry::GTY_ORIENTED_DISC_POINT: return ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_PROCEDURAL; break;
      
      case Geometry::GTY_USER_GEOMETRY     : return ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_PROCEDURAL; break;
      case Geometry::GTY_INSTANCE_ARRAY    : return ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_PROCEDURAL; break;

#if RTC_MAX_INSTANCE_LEVEL_COUNT < 2
      case Geometry::GTY_INSTANCE_CHEAP    :
      case Geometry::GTY_INSTANCE_EXPENSIVE: {
        Instance* instance = scene->get<Instance>(geomID);
        Scene* instanced_scene = (Scene*)instance->object;
        if (instanced_scene->accelBuffer.hasMotionBlur()) {
          return ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_PROCEDURAL;
        }
        if (instanced_scene->hasMotionBlur()) return ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_PROCEDURAL; // we need to handle instances in procedural mode if instanced scene has motion blur
        if (instance->mask & 0xFFFFFF80) return ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_PROCEDURAL; // we need to handle instances in procedural mode if high mask bits are set
        else if (instance->gsubtype == AccelSet::GTY_SUBTYPE_INSTANCE_QUATERNION)
          return GEOMETRY_TYPE(ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_INSTANCE,sizeof(GEOMETRY_INSTANCE_DESC)-sizeof(ze_rtas_builder_instance_geometry_info_ext_t));
        else return ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_INSTANCE;
      }
#else
      case Geometry::GTY_INSTANCE_CHEAP    : return ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_PROCEDURAL; break;
      case Geometry::GTY_INSTANCE_EXPENSIVE: return ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_PROCEDURAL; break;
#endif

      default: assert(false); return ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_PROCEDURAL;
      }
    };

    uint32_t maxTimeSegments = scene->getMaxTimeSegments();
    if (maxTimeSegments < 1) {
      // TODO: remove
      std::cerr << "maxTimeSegments not yet computed. this is unexpected." << std::endl;
    }
    assert(maxTimeSegments > 0);

    bool sceneMotionBlur = false;
    bool hasNativeMotion = false;
    for (size_t geomID=0; geomID<scene->size(); geomID++) {
      Geometry* geom = scene->get(geomID);
      if (geom == nullptr || geom->numTimeSteps <= 1) {
        continue;
      }

      sceneMotionBlur = true;
      const auto type = getType(geomID).type;
      if (type != ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_TRIANGLES_MOTION_BLUR &&
          type != ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_QUADS_MOTION_BLUR &&
          type != ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_PROCEDURAL_MOTION_BLUR) {
        continue;
      }
      const BBox1f geometryRange(geom->time_range.lower, geom->time_range.upper);
      if (!std::isfinite(geometryRange.lower) || !std::isfinite(geometryRange.upper) ||
          geometryRange.lower > geometryRange.upper) {
        throw_RTCError(RTC_ERROR_INVALID_ARGUMENT, "hardware motion blur requires a finite nondecreasing time range");
      }

      hasNativeMotion = true;
    }
    BBox1f mblur_time_range(0,1);
    mvector<ze_rtas_builder_motion_keyframes_ext_desc_t> motionSchedules(
      scene->device, hasNativeMotion ? scene->size() : 0);

    /* calculate size of geometry descriptor buffer */
    size_t totalBytes = 0;
    for (size_t geomID=0; geomID<scene->size(); geomID++)
    {
      Geometry* geom = scene->get(geomID);
      if (geom == nullptr) continue;
      
      const GEOMETRY_TYPE type = getType(geomID);
      align(totalBytes,alignof_RTHWIF_GEOMETRY(type));
      totalBytes += sizeof_RTHWIF_GEOMETRY(type);
    }

    /* fill geomdesc buffers */
    mvector<ze_rtas_builder_geometry_info_ext_t*> geomDescr(scene->device, scene->size());
    mvector<char> geomDescrData(scene->device,totalBytes);

    size_t offset = 0;
    for (size_t geomID=0; geomID<scene->size(); geomID++)
    {
      geomDescr[geomID] = nullptr;     
      Geometry* geom = scene->get(geomID);
      if (geom == nullptr) continue;
      
      const GEOMETRY_TYPE type = getType(geomID);
      align(offset,alignof_RTHWIF_GEOMETRY(type));
      const ze_rtas_builder_motion_keyframes_ext_desc_t* motion = nullptr;
      if (type.type == ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_TRIANGLES_MOTION_BLUR ||
          type.type == ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_QUADS_MOTION_BLUR ||
          type.type == ZE_RTAS_BUILDER_GEOMETRY_TYPE_EXT_PROCEDURAL_MOTION_BLUR) {
        auto& schedule = motionSchedules[geomID];
        schedule = {};
        schedule.stype = ZE_STRUCTURE_TYPE_RTAS_BUILDER_MOTION_KEYFRAMES_EXT_DESC;
        schedule.keyframeCount = geom->numTimeSteps;
        schedule.timeStart = geom->time_range.lower;
        schedule.timeEnd = geom->time_range.upper;
        motion = &schedule;
      }
      createGeometryDesc(&geomDescrData[offset],scene,scene->get(geomID),type,
                         motion);
      geomDescr[geomID] = (ze_rtas_builder_geometry_info_ext_t*) &geomDescrData[offset];
      offset += sizeof_RTHWIF_GEOMETRY(type);
      assert(offset <= geomDescrData.size());
    }
    const bool singleMotionAccel = (hardwareMotion && sceneMotionBlur) || instancedMotionBlur;

    ze_rtas_builder_ext_desc_t builderDesc = {
      ZE_STRUCTURE_TYPE_RTAS_BUILDER_EXT_DESC, nullptr,
      hasNativeMotion ? ZE_RTAS_BUILDER_EXT_VERSION_1_1 : ZE_RTAS_BUILDER_EXT_VERSION_CURRENT
    };
    ze_rtas_builder_ext_handle_t hBuilder = nullptr;
    err = ZeWrapper::zeRTASBuilderCreateExt(hDriver, &builderDesc, &hBuilder);
    if (err != ZE_RESULT_SUCCESS)
      throw_RTCError(RTC_ERROR_UNKNOWN, "ze_rtas_builder creation failed");

    ze_rtas_parallel_operation_ext_handle_t parallelOperation = nullptr;

    /* estimate static accel size */
    BBox1f time_range(0,1);
    ze_rtas_aabb_ext_t bounds;
    ze_rtas_builder_build_op_ext_desc_t args;
    memset(&args,0,sizeof(args));
    args.stype = ZE_STRUCTURE_TYPE_RTAS_BUILDER_BUILD_OP_EXT_DESC;
    args.pNext = nullptr;
    args.rtasFormat = rtasProp.rtasFormat;
    args.buildQuality = convertBuildQuality(scene->quality_flags);
    args.buildFlags = convertBuildFlags(scene->scene_flags,scene->quality_flags);
    args.ppGeometries = (const ze_rtas_builder_geometry_info_ext_t**) geomDescr.data();
    args.numGeometries = geomDescr.size();

#if defined(EMBREE_SYCL_ALLOC_DISPATCH_GLOBALS)
    ze_rtas_builder_build_op_debug_exp_desc_t buildOpDebug = { ZE_STRUCTURE_TYPE_RTAS_BUILDER_BUILD_OP_DEBUG_EXP_DESC };
    buildOpDebug.dispatchGlobalsPtr = gpuDevice->dispatchGlobalsPtr;
    args.pNext = &buildOpDebug;
#endif
    
    ze_rtas_builder_ext_properties_t sizeTotal = { ZE_STRUCTURE_TYPE_RTAS_BUILDER_EXT_PROPERTIES };
    err = ZeWrapper::zeRTASBuilderGetBuildPropertiesExt(hBuilder,&args,&sizeTotal);
    if (err == ZE_RESULT_ERROR_UNSUPPORTED_FEATURE) {
      throw_RTCError(RTC_ERROR_INVALID_OPERATION, "requested RTAS features are unsupported by the device or builder");
    }
    if (err != ZE_RESULT_SUCCESS)
      throw_RTCError(RTC_ERROR_UNKNOWN,"BVH size estimate failed");

    err = ZeWrapper::zeRTASParallelOperationCreateExt(hDriver, &parallelOperation);
    if (err != ZE_RESULT_SUCCESS) {
      throw_RTCError(RTC_ERROR_UNKNOWN, "parallel operation creation failed");
    }

    /* allocate scratch buffer */
    mvector<char> scratchBuffer(scene->device,sizeTotal.scratchBufferSizeBytes);

    /* build BVH */
    BBox3f fullBounds = empty;
    while (true)
    {
      const uint32_t numBuilds = singleMotionAccel ? 1 : maxTimeSegments;
      const size_t bytes = numBuilds*sizeTotal.rtasBufferSizeBytesExpected;

      /* allocate BVH data */
      if (accel.size() < bytes) accel.resize(bytes);
      memset(accel.data(),0,accel.size()); // FIXME: not required

      /* build BVH for each time segment (a single build through the
       * hardware mblur path when the scene emits mblur geometry) */
      for (uint32_t i=0; i<numBuilds; i++)
      {
        const float t0 = float(i+0)/float(maxTimeSegments);
        const float t1 = float(i+1)/float(maxTimeSegments);
        time_range = BBox1f(t0,t1);
        
        void* accelBuffer = accel.data() + i*sizeTotal.rtasBufferSizeBytesExpected;
        size_t accelBufferBytes = sizeTotal.rtasBufferSizeBytesExpected;
        bounds = { { INFINITY, INFINITY, INFINITY }, { -INFINITY, -INFINITY, -INFINITY } };
        
        err = ZeWrapper::zeRTASBuilderBuildExt(hBuilder,&args,
                                        scratchBuffer.data(),scratchBuffer.size(),
                                        accelBuffer, accelBufferBytes,
                                        parallelOperation,
                                        singleMotionAccel ? (void*) &mblur_time_range : (void*) &time_range,
                                        &bounds, nullptr);
        if (parallelOperation)
        {
          assert(err == ZE_RESULT_EXT_RTAS_BUILD_DEFERRED);

          ze_rtas_parallel_operation_ext_properties_t prop = { ZE_STRUCTURE_TYPE_RTAS_PARALLEL_OPERATION_EXT_PROPERTIES };
          err = ZeWrapper::zeRTASParallelOperationGetPropertiesExt(parallelOperation,&prop);
          if (err != ZE_RESULT_SUCCESS)
            throw_RTCError(RTC_ERROR_UNKNOWN, "get max concurrency failed");
          
          parallel_for(prop.maxConcurrency, [&](uint32_t) { err = ZeWrapper::zeRTASParallelOperationJoinExt(parallelOperation); });
        }
        
        fullBounds.extend(*(BBox3f*) &bounds);

        if (err == ZE_RESULT_EXT_RTAS_BUILD_RETRY)
        {
          if (sizeTotal.rtasBufferSizeBytesExpected == sizeTotal.rtasBufferSizeBytesMaxRequired)
            throw_RTCError(RTC_ERROR_UNKNOWN,"build error");
          
          sizeTotal.rtasBufferSizeBytesExpected = std::min(sizeTotal.rtasBufferSizeBytesMaxRequired,(size_t(1.2*sizeTotal.rtasBufferSizeBytesExpected)+127)&-128);
          break;
        }
        
        if (err != ZE_RESULT_SUCCESS) break;
      }
      if (err != ZE_RESULT_EXT_RTAS_BUILD_RETRY) break;
    }

    if (err != ZE_RESULT_SUCCESS)
      throw_RTCError(RTC_ERROR_UNKNOWN,"build error");

    /* destroy parallel operation */
    err = ZeWrapper::zeRTASParallelOperationDestroyExt(parallelOperation);
    if (err != ZE_RESULT_SUCCESS)
      throw_RTCError(RTC_ERROR_UNKNOWN, "parallel operation destruction failed");

    /* destroy rtas builder again */
    err = ZeWrapper::zeRTASBuilderDestroyExt(hBuilder);
    if (err != ZE_RESULT_SUCCESS)
      throw_RTCError(RTC_ERROR_UNKNOWN, "ze_rtas_builder destruction failed");

    return std::make_tuple(fullBounds, sizeTotal.rtasBufferSizeBytesExpected, singleMotionAccel);
  }

  AccelBuffer::AccelBuffer(Device *device) : device(device)
  {
    DeviceGPU *gpu_device = dynamic_cast<DeviceGPU *>(device);

    if (!gpu_device)
    {
      throw_RTCError(RTC_ERROR_INVALID_ARGUMENT, "AccelBuffer constructor called with non-GPU device");
    }

    unifiedMemory = gpu_device->has_unified_memory();
    if (unifiedMemory)
    {
      accelBufferShared = AccelBufferData(AccelAllocator<char>(device, gpu_device->getGPUDevice(), gpu_device->getGPUContext(), sycl::usm::alloc::shared), 0);
    }
    else
    {
      accelBufferHost = AccelBufferData(AccelAllocator<char>(device, gpu_device->getGPUDevice(), gpu_device->getGPUContext(), sycl::usm::alloc::host), 0);
      accelBufferDevice = AccelBufferData(AccelAllocator<char>(device, gpu_device->getGPUDevice(), gpu_device->getGPUContext(), sycl::usm::alloc::device), 0);
    }
  }

  void AccelBuffer::build(Scene *scene)
  {
    auto [aabb, stride, mblur] = rthwifBuild(scene, getAccelBufferData());
    hwaccel_stride = stride;
    hwaccel_bounds = aabb;
    hardwareMotionBlur = mblur;
  }

  sycl::event AccelBuffer::commit(sycl::queue queue)
  {
    if (unifiedMemory) {
      hwaccel = (char*)accelBufferShared.data();
      return sycl::event();
    }

    auto deviceGPU = reinterpret_cast<DeviceGPU*>(device);
    if (!deviceGPU) {
      return sycl::event();
    }

    if (accelBufferDevice.size() != accelBufferHost.size())
      accelBufferDevice.resize(accelBufferHost.size());

    sycl::event event = queue.memcpy(accelBufferDevice.data(), accelBufferHost.data(), accelBufferHost.size());

    hwaccel = (char*)accelBufferDevice.data();

    return event;
  }

}
