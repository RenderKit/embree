// SPDX-License-Identifier: Apache-2.0

#include "../../../../common/sys/platform.h"

#if defined(EMBREE_ARM64)
#include "../../../external/catch.hpp"
#include "../../../../common/simd/arm/emulation.h"

namespace dpps_neon_unit_test {

template<int code>
void check_mask(const float* a, const float* b)
{
  float expected = 0;
  for (int lane = 0; lane < 4; ++lane)
    expected += (code & (0x10 << lane)) ? a[lane] * b[lane] : 0;

  float lanes[4];
  vst1q_f32(lanes, dpps_neon<code>(vld1q_f32(a), vld1q_f32(b)));
  for (int lane = 0; lane < 4; ++lane) {
    INFO("mask: " << code << ", lane: " << lane);
    REQUIRE(lanes[lane] == ((code & (1 << lane)) ? expected : 0));
  }
}

template<int code>
struct CheckMasks
{
  static void run(const float* a, const float* b) {
    check_mask<code>(a, b);
    CheckMasks<code - 1>::run(a, b);
  }
};

template<>
struct CheckMasks<0>
{
  static void run(const float* a, const float* b) { check_mask<0>(a, b); }
};

TEST_CASE("Test NEON dot product masks", "[simd][dpps_neon]")
{
  // Exactly representable mixed-sign products also cover the 0x7f/0xff specializations.
  const float a[4] = {1, -2, 3, -4};
  const float b[4] = {5, 6, -7, -8};
  CheckMasks<255>::run(a, b);
}

}
#endif
