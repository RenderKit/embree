// Copyright 2009-2021 Intel Corporation
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include "../simd/simd.h"
#include "parallel_for.h"
#include <algorithm>

namespace embree
{
  template<class T>
    __forceinline void insertionsort_ascending(T *__restrict__ array, const size_t length)
  {
    for(size_t i = 1;i<length;++i)
    {
      T v = array[i];
      size_t j = i;
      while(j > 0 && v < array[j-1])
      {
        array[j] = array[j-1];
        --j;
      }
      array[j] = v;
    }
  }
  
  template<class T>
    __forceinline void insertionsort_decending(T *__restrict__ array, const size_t length)
  {
    for(size_t i = 1;i<length;++i)
    {
      T v = array[i];
      size_t j = i;
      while(j > 0 && v > array[j-1])
      {
        array[j] = array[j-1];
        --j;
      }
      array[j] = v;
    }
  }
  
  template<class T> 
    void quicksort_ascending(T *__restrict__ t, 
			     const ssize_t begin, 
			     const ssize_t end)
  {
    if (likely(begin < end)) 
    {      
      const T pivotvalue = t[begin];
      ssize_t left  = begin - 1;
      ssize_t right = end   + 1;
      
      while(1) 
      {
        while (t[--right] > pivotvalue);
        while (t[++left] < pivotvalue);
        
        if (left >= right) break;
        
        const T temp = t[right];
        t[right] = t[left];
        t[left] = temp;
      }
      
      const int pivot = right;
      quicksort_ascending(t, begin, pivot);
      quicksort_ascending(t, pivot + 1, end);
    }
  }
  
  template<class T> 
    void quicksort_decending(T *__restrict__ t, 
			     const ssize_t begin, 
			     const ssize_t end)
  {
    if (likely(begin < end)) 
    {
      const T pivotvalue = t[begin];
      ssize_t left  = begin - 1;
      ssize_t right = end   + 1;
      
      while(1) 
      {
        while (t[--right] < pivotvalue);
        while (t[++left] > pivotvalue);
        
        if (left >= right) break;
        
        const T temp = t[right];
        t[right] = t[left];
        t[left] = temp;
      }
      
      const int pivot = right;
      quicksort_decending(t, begin, pivot);
      quicksort_decending(t, pivot + 1, end);
    }
  }
  
  
  template<class T, ssize_t THRESHOLD> 
    void quicksort_insertionsort_ascending(T *__restrict__ t, 
					   const ssize_t begin, 
					   const ssize_t end)
  {
    if (likely(begin < end)) 
    {      
      const ssize_t size = end-begin+1;
      if (likely(size <= THRESHOLD))
      {
        insertionsort_ascending<T>(&t[begin],size);
      }
      else
      {
        const T pivotvalue = t[begin];
        ssize_t left  = begin - 1;
        ssize_t right = end   + 1;
        
        while(1) 
        {
          while (t[--right] > pivotvalue);
          while (t[++left] < pivotvalue);
          
          if (left >= right) break;
          
          const T temp = t[right];
          t[right] = t[left];
          t[left] = temp;
        }
        
        const ssize_t pivot = right;
        quicksort_insertionsort_ascending<T,THRESHOLD>(t, begin, pivot);
        quicksort_insertionsort_ascending<T,THRESHOLD>(t, pivot + 1, end);
      }
    }
  }
  
  
  template<class T, ssize_t THRESHOLD> 
    void quicksort_insertionsort_decending(T *__restrict__ t, 
					   const ssize_t begin, 
					   const ssize_t end)
  {
    if (likely(begin < end)) 
    {
      const ssize_t size = end-begin+1;
      if (likely(size <= THRESHOLD))
      {
        insertionsort_decending<T>(&t[begin],size);
      }
      else
      {
        
        const T pivotvalue = t[begin];
        ssize_t left  = begin - 1;
        ssize_t right = end   + 1;
        
        while(1) 
        {
          while (t[--right] < pivotvalue);
          while (t[++left] > pivotvalue);
          
          if (left >= right) break;
          
          const T temp = t[right];
          t[right] = t[left];
          t[left] = temp;
        }
        
        const ssize_t pivot = right;
        quicksort_insertionsort_decending<T,THRESHOLD>(t, begin, pivot);
        quicksort_insertionsort_decending<T,THRESHOLD>(t, pivot + 1, end);
      }
    }
  }
  
  template<typename T>
    static void radixsort32(T* const morton, const size_t num, const unsigned int shift = 3*8)
  {
    static const unsigned int BITS = 8;
    static const unsigned int BUCKETS = (1 << BITS);
    static const unsigned int CMP_SORT_THRESHOLD = 16;
    
    __aligned(64) unsigned int count[BUCKETS];
    
    /* clear buckets */
    for (size_t i=0;i<BUCKETS;i++) count[i] = 0;
    
    /* count buckets */
#if defined(__INTEL_COMPILER)
#pragma nounroll
#endif
    for (size_t i=0;i<num;i++)
      count[(unsigned(morton[i]) >> shift) & (BUCKETS-1)]++;
    
    /* prefix sums */
    __aligned(64) unsigned int head[BUCKETS];
    __aligned(64) unsigned int tail[BUCKETS];
    
    head[0] = 0;
    for (size_t i=1; i<BUCKETS; i++)    
      head[i] = head[i-1] + count[i-1];
    
    for (size_t i=0; i<BUCKETS-1; i++)    
      tail[i] = head[i+1];
    
    tail[BUCKETS-1] = head[BUCKETS-1] + count[BUCKETS-1];
    
    assert(tail[BUCKETS-1] == head[BUCKETS-1] + count[BUCKETS-1]);      
    assert(tail[BUCKETS-1] == num);      
    
    /* in-place swap */      
    for (size_t i=0;i<BUCKETS;i++)
    {
      /* process bucket */
      while(head[i] < tail[i])
      {
        T v = morton[head[i]];
        while(1)
        {
          const size_t b = (unsigned(v) >> shift) & (BUCKETS-1);
          if (b == i) break;
          std::swap(v,morton[head[b]++]);
        }
        assert((unsigned(v) >> shift & (BUCKETS-1)) == i);
        morton[head[i]++] = v;
      }
    }
    if (shift == 0) return;
    
    size_t offset = 0;
    for (size_t i=0;i<BUCKETS;i++)
      if (count[i])
      {
        
        for (size_t j=offset;j<offset+count[i]-1;j++)
          assert(((unsigned(morton[j]) >> shift) & (BUCKETS-1)) == i);
        
        if (unlikely(count[i] < CMP_SORT_THRESHOLD))
          insertionsort_ascending(morton + offset, count[i]);
        else
          radixsort32(morton + offset, count[i], shift-BITS);
        
        for (size_t j=offset;j<offset+count[i]-1;j++)
          assert(morton[j] <= morton[j+1]);
        
        offset += count[i];
      }      
  }    

  template<typename Ty, typename Key>
    class ParallelRadixSort
  {
    static const size_t MAX_TASKS = 64;
    static const size_t BITS = 8;
    static const size_t BUCKETS = (1 << BITS);
    typedef unsigned int TyRadixCount[BUCKETS];
    
    template<typename T>
      static bool compare(const T& v0, const T& v1) {
      return (Key)v0 < (Key)v1;
    }

  private:
    ParallelRadixSort (const ParallelRadixSort& other) DELETED; // do not implement
    ParallelRadixSort& operator= (const ParallelRadixSort& other) DELETED; // do not implement

    
  public:
    ParallelRadixSort (Ty* const src, Ty* const tmp, const size_t N)
      : radixCount(nullptr), src(src), tmp(tmp), N(N) {}

    void sort(const size_t blockSize)
    {
      assert(blockSize > 0);
      
      /* perform single threaded sort for small N */
      if (N<=blockSize) // handles also special case of 0!
      {	  
        /* do inplace sort inside destination array */
        std::sort(src,src+N,compare<Ty>);
      }
      
      /* perform parallel sort for large N */
      else 
      {
        const size_t numThreads = min((N+blockSize-1)/blockSize,TaskScheduler::threadCount(),size_t(MAX_TASKS));
        tbbRadixSort(numThreads);
      }
    }

    ~ParallelRadixSort()
    {
      alignedFree(radixCount); 
      radixCount = nullptr;
    }
    
  private:
    static __forceinline size_t extractDigit(const Key key, const size_t pass)
    {
#if defined(__64BIT__)
      return ((size_t)key >> (pass * BITS)) & (size_t)(BUCKETS - 1);
#else
      return (size_t)((key >> (Key)(pass * BITS)) & (Key)(BUCKETS - 1));
#endif
    }

    template<size_t PASSES>
    static void localRadixSortLSD(Ty* const srcBuf,
                                  Ty* const tmpBuf,
                                  Ty* const finalDst,
                                  const size_t len,
                                  const size_t numPasses,
                                  const bool* globalSkip)
    {
      size_t activePasses[PASSES];
      size_t numActive = 0;
      for (size_t p = 0; p < numPasses; p++) {
        if (!globalSkip[p])
          activePasses[numActive++] = p;
      }
      if (numActive == 0) {
        if (srcBuf != finalDst)
          std::copy(srcBuf, srcBuf + len, finalDst);
        return;
      }

      __aligned(64) unsigned int hist[PASSES][BUCKETS];
      for (size_t a = 0; a < numActive; a++)
        for (size_t b = 0; b < BUCKETS; b++)
          hist[a][b] = 0;

      /* branchless fused histogram for full PASSES or compacted active passes */
      if (numActive == PASSES) {
        for (size_t i = 0; i < len; i++) {
          const Key key = (Key)srcBuf[i];
          for (size_t p = 0; p < PASSES; p++)
            hist[p][extractDigit(key, p)]++;
        }
      } else {
        for (size_t i = 0; i < len; i++) {
          const Key key = (Key)srcBuf[i];
          for (size_t a = 0; a < numActive; a++)
            hist[a][extractDigit(key, activePasses[a])]++;
        }
      }

      Ty* curIn = srcBuf;
      Ty* curOut = tmpBuf;
      for (size_t a = 0; a < numActive; a++) {
        const size_t pass = activePasses[a];

        __aligned(64) unsigned int offset[BUCKETS];
        unsigned int sum = 0;
        bool singleBucket = false;
        for (size_t b = 0; b < BUCKETS; b++) {
          const unsigned int c = hist[a][b];
          offset[b] = sum;
          sum += c;
          if (size_t(c) == len)
            singleBucket = true;
        }
        if (singleBucket) continue;

        const Ty* __restrict const inPtr = curIn;
        Ty* __restrict const outPtr = curOut;
#if defined(__INTEL_COMPILER)
#pragma nounroll
#endif
        for (size_t i = 0; i < len; i++) {
          const Ty elt = inPtr[i];
          outPtr[offset[extractDigit((Key)elt, pass)]++] = elt;
        }
        std::swap(curIn, curOut);
      }

      if (curIn != finalDst)
        std::copy(curIn, curIn + len, finalDst);
    }

    template<size_t PASSES>
    void parallelRadixSortRange(Ty* const srcBuf,
                                Ty* const tmpBuf,
                                Ty* const finalDst,
                                const size_t len,
                                const size_t numTasks,
                                const size_t numPasses,
                                const bool* parentSkip,
                                affinity_partitioner& ap)
    {
      if (len == 0) return;

      /* compute fused histogram for remaining passes in one parallel read */
      parallel_for_affinity(numTasks, [&](size_t threadIndex) {
        const size_t startID = (threadIndex + 0) * len / numTasks;
        const size_t endID   = (threadIndex + 1) * len / numTasks;

        __aligned(64) unsigned int localCount[PASSES][BUCKETS];
        for (size_t p = 0; p < numPasses; p++) {
          if (parentSkip[p]) continue;
          for (size_t b = 0; b < BUCKETS; b++)
            localCount[p][b] = 0;
        }

        const Ty* __restrict const inPtr = srcBuf;
        if (numPasses == PASSES) {
          for (size_t i = startID; i < endID; i++) {
            const Key key = (Key)inPtr[i];
            for (size_t p = 0; p < PASSES; p++)
              localCount[p][extractDigit(key, p)]++;
          }
        } else {
          size_t activePasses[PASSES];
          size_t numActive = 0;
          for (size_t p = 0; p < numPasses; p++) {
            if (!parentSkip[p])
              activePasses[numActive++] = p;
          }
          for (size_t i = startID; i < endID; i++) {
            const Key key = (Key)inPtr[i];
            for (size_t a = 0; a < numActive; a++)
              localCount[activePasses[a]][extractDigit(key, activePasses[a])]++;
          }
        }

        for (size_t p = 0; p < numPasses; p++) {
          if (!parentSkip[p])
            std::copy(localCount[p], localCount[p] + BUCKETS, radixCount[p * numTasks + threadIndex]);
        }
      }, ap);

      /* compute global bucket totals and detect constant passes */
      bool skipPass[PASSES];
      for (size_t p = 0; p < PASSES; p++)
        skipPass[p] = true;

      size_t msbPass = PASSES;
      for (size_t p = 0; p < numPasses; p++) {
        if (parentSkip[p]) continue;
        bool singleBucket = false;
        for (size_t b = 0; b < BUCKETS; b++) {
          unsigned int bTotal = 0;
          for (size_t t = 0; t < numTasks; t++)
            bTotal += radixCount[p * numTasks + t][b];
          if (size_t(bTotal) == len)
            singleBucket = true;
        }
        skipPass[p] = singleBucket;
        if (!singleBucket)
          msbPass = p;
      }

      if (msbPass == PASSES) {
        if (srcBuf != finalDst) {
          parallel_for_affinity(numTasks, [&](size_t threadIndex) {
            const size_t startID = (threadIndex + 0) * len / numTasks;
            const size_t endID   = (threadIndex + 1) * len / numTasks;
            std::copy(srcBuf + startID, srcBuf + endID, finalDst + startID);
          }, ap);
        }
        return;
      }

      /* prefix-sum per-thread offsets for the highest active byte */
      unsigned int bucketStart[BUCKETS];
      unsigned int bucketCount[BUCKETS];
      unsigned int sum = 0;
      for (size_t b = 0; b < BUCKETS; b++) {
        bucketStart[b] = sum;
        unsigned int bTotal = 0;
        for (size_t t = 0; t < numTasks; t++) {
          const unsigned int c = radixCount[msbPass * numTasks + t][b];
          radixCount[msbPass * numTasks + t][b] = sum;
          sum += c;
          bTotal += c;
        }
        bucketCount[b] = bTotal;
      }

      /* stable MSB partition: srcBuf -> tmpBuf (reuses fused histogram directly) */
      parallel_for_affinity(numTasks, [&](size_t threadIndex) {
        const size_t startID = (threadIndex + 0) * len / numTasks;
        const size_t endID   = (threadIndex + 1) * len / numTasks;

        __aligned(64) unsigned int offset[BUCKETS];
        std::copy(radixCount[msbPass * numTasks + threadIndex],
                  radixCount[msbPass * numTasks + threadIndex] + BUCKETS,
                  offset);

        const Ty* __restrict const inPtr = srcBuf;
        Ty* __restrict const outPtr = tmpBuf;
#if defined(__INTEL_COMPILER)
#pragma nounroll
#endif
        for (size_t i = startID; i < endID; i++) {
          const Ty elt = inPtr[i];
          outPtr[offset[extractDigit((Key)elt, msbPass)]++] = elt;
        }
      }, ap);

      bool hasLowerActive = false;
      for (size_t p = 0; p < msbPass; p++)
        hasLowerActive |= !skipPass[p];

      if (!hasLowerActive) {
        if (tmpBuf != finalDst) {
          parallel_for_affinity(numTasks, [&](size_t threadIndex) {
            const size_t startID = (threadIndex + 0) * len / numTasks;
            const size_t endID   = (threadIndex + 1) * len / numTasks;
            std::copy(tmpBuf + startID, tmpBuf + endID, finalDst + startID);
          }, ap);
        }
        return;
      }

      /* sort small buckets in parallel inside L1/L2 cache; recurse on skewed large buckets */
      const size_t largeThreshold = max(size_t(16384), N / numTasks);
      size_t smallBuckets[BUCKETS];
      size_t numSmall = 0;
      for (size_t b = 0; b < BUCKETS; b++) {
        const size_t cnt = bucketCount[b];
        if (cnt == 0) continue;
        if (cnt == 1) {
          if (tmpBuf != finalDst)
            finalDst[bucketStart[b]] = tmpBuf[bucketStart[b]];
        } else if (cnt <= largeThreshold) {
          smallBuckets[numSmall++] = b;
        }
      }

      if (numSmall > 0) {
        parallel_for(numSmall, [&](size_t idx) {
          const size_t b = smallBuckets[idx];
          const size_t start = bucketStart[b];
          const size_t cnt = bucketCount[b];
          localRadixSortLSD<PASSES>(tmpBuf + start, srcBuf + start, finalDst + start, cnt, msbPass, skipPass);
        });
      }

      for (size_t b = 0; b < BUCKETS; b++) {
        const size_t cnt = bucketCount[b];
        if (cnt > largeThreshold) {
          const size_t start = bucketStart[b];
          parallelRadixSortRange<PASSES>(tmpBuf + start, srcBuf + start, finalDst + start, cnt, numTasks, msbPass, skipPass, ap);
        }
      }
    }

    template<size_t PASSES>
    void tbbRadixSortPasses(const size_t numTasks)
    {
      const bool noGlobalSkip[PASSES] = {};
      if (numTasks == 1) {
        localRadixSortLSD<PASSES>(src, tmp, src, N, PASSES, noGlobalSkip);
        return;
      }

      radixCount = (TyRadixCount*) alignedMalloc(PASSES * numTasks * sizeof(TyRadixCount), 64);
      affinity_partitioner ap;
      parallelRadixSortRange<PASSES>(src, tmp, src, N, numTasks, PASSES, noGlobalSkip, ap);
    }

    void tbbRadixSort(const size_t numTasks)
    {
      if (sizeof(Key) == sizeof(uint32_t))
        tbbRadixSortPasses<4>(numTasks);
      else if (sizeof(Key) == sizeof(uint64_t))
        tbbRadixSortPasses<8>(numTasks);
    }
    
  private:
    TyRadixCount* radixCount;
    Ty* const src;
    Ty* const tmp;
    const size_t N;
  };

  template<typename Ty>
    void radix_sort(Ty* const src, Ty* const tmp, const size_t N, const size_t blockSize = 8192)
  {
    ParallelRadixSort<Ty,Ty>(src,tmp,N).sort(blockSize);
  }
  
  template<typename Ty, typename Key>
    void radix_sort(Ty* const src, Ty* const tmp, const size_t N, const size_t blockSize = 8192)
  {
    ParallelRadixSort<Ty,Key>(src,tmp,N).sort(blockSize);
  }
  
  template<typename Ty>
    void radix_sort_u32(Ty* const src, Ty* const tmp, const size_t N, const size_t blockSize = 8192) {
    radix_sort<Ty,uint32_t>(src,tmp,N,blockSize);
  }
  
  template<typename Ty>
    void radix_sort_u64(Ty* const src, Ty* const tmp, const size_t N, const size_t blockSize = 8192) {
    radix_sort<Ty,uint64_t>(src,tmp,N,blockSize);
  }
}
