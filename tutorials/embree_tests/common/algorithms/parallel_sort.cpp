// Copyright 2009-2021 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#include "../../../external/catch.hpp"
#include "../common/algorithms/parallel_sort.h"

using namespace embree;

namespace parallel_sort_unit_test {

template<typename Key>
bool run_sort_test()
{
  bool passed = true;
  const size_t M = 10;

  for (size_t N = 10; N < 1000000; N = size_t(2.1 * N))
  {
    std::vector<Key> src(N);
    memset(src.data(), 0, N * sizeof(Key));
    std::vector<Key> tmp(N);
    memset(tmp.data(), 0, N * sizeof(Key));
    for (size_t i = 0; i < N; i++)
      src[i] = uint64_t(rand()) * uint64_t(rand());

    /* calculate checksum */
    Key sum0 = 0;
    for (size_t i = 0; i < N; i++)
      sum0 += src[i];

    /* sort numbers */
    for (size_t i = 0; i < M; i++)
    {
      radix_sort<Key>(src.data(), tmp.data(), N);
    }

    /* calculate checksum */
    Key sum1 = 0;
    for (size_t i = 0; i < N; i++)
      sum1 += src[i];
    if (sum0 != sum1)
      passed = false;

    /* check if numbers are sorted */
    for (size_t i = 1; i < N; i++)
      passed &= src[i - 1] <= src[i];
  }

  return passed;
}

template<typename Key>
bool run_edge_and_skip_test()
{
  const size_t sizes[] = {0, 1, 2, 17, 1024, 10000};
  const size_t blockSizes[] = {1, 16, 1024, 8192};

  for (size_t bs : blockSizes)
  {
    for (size_t N : sizes)
    {
      for (int pattern = 0; pattern < 4; pattern++)
      {
        std::vector<Key> orig(N);
        for (size_t i = 0; i < N; i++)
        {
          uint64_t v = uint64_t(i * 2654435761ULL) ^ uint64_t(i >> 3);
          if (pattern == 0) orig[i] = Key(v);                                 // all bytes vary
          else if (pattern == 1) orig[i] = Key(0x5A5A5A5AULL);                // constant (all passes skipped)
          else if (pattern == 2) orig[i] = Key(0xAA000000ULL | (v & 0xFFULL)); // 1 varying byte (odd active passes)
          else orig[i] = Key((v & 0x00FFFFFFULL) | 0x33000000ULL);            // 3 varying bytes (odd active passes)
        }
        std::vector<Key> src = orig;
        std::vector<Key> tmp(N, Key(~uint64_t(0)));
        std::vector<Key> ref = orig;
        std::sort(ref.begin(), ref.end());

        radix_sort<Key>(src.data(), tmp.data(), N, bs);
        if (src != ref) return false;
      }
    }
  }
  return true;
}

template<typename Key>
struct KeyIndex {
  Key key;
  size_t index;
  operator Key() const { return key; }
};

template<typename Key>
bool run_stability_test()
{
  const size_t N = 10000;
  std::vector<KeyIndex<Key>> src(N), tmp(N);
  for (size_t i = 0; i < N; i++)
  {
    src[i].key = Key(((i * 17) & 0xFFULL) | (((i * 31) & 0xFFULL) << 16));
    src[i].index = i;
  }
  radix_sort<KeyIndex<Key>, Key>(src.data(), tmp.data(), N, 1024);
  for (size_t i = 1; i < N; i++)
  {
    if (src[i - 1].key > src[i].key) return false;
    if (src[i - 1].key == src[i].key && src[i - 1].index >= src[i].index) return false;
  }
  return true;
}

TEST_CASE("Test parallel_sort (uint32_t)", "[parallel_sort_uint32_t]")
{
  REQUIRE(run_sort_test<uint32_t>());
  REQUIRE(run_edge_and_skip_test<uint32_t>());
  REQUIRE(run_stability_test<uint32_t>());
}

TEST_CASE("Test parallel_sort (uint64_t)", "[parallel_sort_uint64_t]")
{
  REQUIRE(run_sort_test<uint64_t>());
  REQUIRE(run_edge_and_skip_test<uint64_t>());
  REQUIRE(run_stability_test<uint64_t>());
}

}
