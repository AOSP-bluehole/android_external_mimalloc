/* ----------------------------------------------------------------------------
 * Bionic libc internal bridge to mimalloc.
 * Exposes hidden lifecycle, synchronization, heap iteration, and statistics
 * primitives needed by bionic/libc/bionic/mimalloc_wrapper.cpp.
 * ----------------------------------------------------------------------------*/
#pragma once
#ifndef MIMALLOC_BIONIC_H
#define MIMALLOC_BIONIC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Number of non-huge size bins tracked in mimalloc statistics (MI_BIN_HUGE). */
#define MI_BIONIC_BIN_COUNT 73U

void _mi_bionic_process_init(void);
void _mi_bionic_disable_memory_tagging(void);
void _mi_bionic_locks_acquire(void);
void _mi_bionic_locks_release(void);
void _mi_bionic_fork_child(void);
void _mi_bionic_purge(bool force_all);
void _mi_bionic_log_stats(void);

int _mi_bionic_malloc_iterate(uintptr_t base, size_t size,
                              void (*callback)(uintptr_t base, size_t size, void* arg),
                              void* arg);

void _mi_bionic_mallinfo_collect(size_t* out_committed, size_t* out_allocated,
                                 size_t* bin_sizes, size_t* bin_counts,
                                 size_t max_bins, size_t* out_huge_bytes);

#ifdef __cplusplus
}
#endif

#endif  // MIMALLOC_BIONIC_H
