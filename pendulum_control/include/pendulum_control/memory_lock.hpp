// Copyright 2026 Open Source Robotics Foundation, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef PENDULUM_CONTROL__MEMORY_LOCK_HPP_
#define PENDULUM_CONTROL__MEMORY_LOCK_HPP_

#include <malloc.h>
#include <sys/mman.h>
#include <sys/resource.h>
#include <unistd.h>

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <new>
#include <vector>

namespace pendulum_control
{

/// Lock all current and future memory into RAM and prefault the heap.
/**
 * Disables malloc trimming and mmap so freed memory stays in the locked heap, then allocates and
 * touches heap memory until no new pagefaults are seen (or max_size is reached), and frees it.
 * Later allocations then reuse already-faulted pages.
 *
 * \param[in] max_size Upper bound on the amount of heap to prefault, in bytes.
 * \return 0 on success, -1 on failure (for example, insufficient permission to lock memory).
 */
inline int lock_and_prefault_dynamic(uint64_t max_size = 8ULL * 1024 * 1024 * 1024)
{
  if (mlockall(MCL_CURRENT | MCL_FUTURE) != 0) {
    perror("mlockall failed");
    return -1;
  }

  // Turn off malloc trimming.
  if (mallopt(M_TRIM_THRESHOLD, -1) == 0) {
    perror("mallopt for trim threshold failed");
    munlockall();
    return -1;
  }

  // Turn off mmap usage.
  if (mallopt(M_MMAP_MAX, 0) == 0) {
    perror("mallopt for mmap failed");
    mallopt(M_TRIM_THRESHOLD, 128 * 1024);
    munlockall();
    return -1;
  }

  const size_t chunk_size = 64 * static_cast<size_t>(sysconf(_SC_PAGESIZE));
  std::vector<char *> chunks;
  chunks.reserve(static_cast<size_t>(max_size / chunk_size));

  rusage usage;
  getrusage(RUSAGE_SELF, &usage);
  long prev_minflt = usage.ru_minflt;  // NOLINT for C type long
  long prev_majflt = usage.ru_majflt;  // NOLINT for C type long
  bool saw_pagefaults = true;
  uint64_t total_size = 0;

  // Prefault until no more pagefaults are seen.
  while (saw_pagefaults) {
    char * chunk = new (std::nothrow) char[chunk_size];
    if (chunk == nullptr) {
      fprintf(stderr, "Ran out of memory while prefaulting, unlocking memory.\n");
      for (char * c : chunks) {
        delete[] c;
      }
      mallopt(M_TRIM_THRESHOLD, 128 * 1024);
      mallopt(M_MMAP_MAX, 65536);
      munlockall();
      return -1;
    }
    memset(chunk, 0, chunk_size);
    total_size += chunk_size;

    // Once max_size is reached, free each new chunk immediately so the heap stops growing.
    if (total_size >= max_size) {
      delete[] chunk;
    } else {
      chunks.push_back(chunk);
    }

    getrusage(RUSAGE_SELF, &usage);
    saw_pagefaults = usage.ru_minflt != prev_minflt || usage.ru_majflt != prev_majflt;
    prev_minflt = usage.ru_minflt;
    prev_majflt = usage.ru_majflt;
  }

  for (char * c : chunks) {
    delete[] c;
  }
  return 0;
}

}  // namespace pendulum_control

#endif  // PENDULUM_CONTROL__MEMORY_LOCK_HPP_
