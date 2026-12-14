// Copyright 2009-2021 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include "../level_zero/ze_api.h"
#include "ze_rtas_motion_blur_ext.h"

namespace embree
{
  template<typename Create, typename Destroy>
  ze_result_t probeHardwareMotion(ze_rtas_format_ext_t format, Create create, Destroy destroy,
                                  bool& supported)
  {
    supported = false;
    // Temporary proxy until the motion capability query is implemented.
    if (format != static_cast<ze_rtas_format_ext_t>(3)) {
      return ZE_RESULT_SUCCESS;
    }

    ze_rtas_builder_ext_desc_t desc = {
      ZE_STRUCTURE_TYPE_RTAS_BUILDER_EXT_DESC, nullptr, ZE_RTAS_BUILDER_EXT_VERSION_1_1
    };
    ze_rtas_builder_ext_handle_t builder = nullptr;
    ze_result_t result = create(&desc, &builder);
    if (result == ZE_RESULT_ERROR_INVALID_ENUMERATION ||
        result == ZE_RESULT_ERROR_UNSUPPORTED_ENUMERATION ||
        result == ZE_RESULT_ERROR_UNSUPPORTED_VERSION ||
        result == ZE_RESULT_ERROR_UNSUPPORTED_FEATURE) {
      return ZE_RESULT_SUCCESS;
    }
    if (result != ZE_RESULT_SUCCESS) {
      return result;
    }
    if (!builder) {
      return ZE_RESULT_ERROR_INVALID_NULL_HANDLE;
    }

    result = destroy(builder);
    if (result == ZE_RESULT_SUCCESS) {
      supported = true;
    }
    return result;
  }
}
