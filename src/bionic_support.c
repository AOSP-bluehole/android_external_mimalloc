/* ----------------------------------------------------------------------------
 * Bionic libc internal integration helpers for mimalloc.
 * ----------------------------------------------------------------------------*/
#include <sys/cdefs.h>

#if defined(__BIONIC__)

#include "mimalloc.h"
#include "mimalloc-stats.h"
#include "mimalloc-bionic.h"

#include "mimalloc/types.h"
#include "mimalloc/prim/prim.h"
#include "mimalloc/prim/prim-tls.h"
#include "mimalloc/util/options.h"
#include "mimalloc/util/stats.h"
#include "mimalloc/alloc/page.h"
#include "mimalloc/heap/process.h"
#include "mimalloc/heap/subproc.h"
#include "mimalloc/heap/heap.h"
#include "mimalloc/heap/theap.h"

#include <unistd.h>
#include <async_safe/log.h>

__attribute__((weak, visibility("hidden")))
int async_safe_write_log(int priority, const char* tag, const char* msg);

static inline uintptr_t mi_bionic_untag_addr(uintptr_t addr) {
#if defined(__aarch64__)
  return addr & ((1ULL << 56) - 1);
#else
  return addr;
#endif
}

mi_decl_hidden void _mi_bionic_process_init(void) {
  /*
   * Android system daemons default to immediate dirty-page purging (0 ms) to
   * keep idle RSS low; applications enable delayed purging via
   * MALLOC_USE_APP_DEFAULTS or Zygote mallopt(M_DECAY_TIME, 1).
   */
  mi_option_set_default(mi_option_purge_delay, 0);
  _mi_auto_process_init();
}

mi_decl_hidden void _mi_bionic_disable_memory_tagging(void) {
  mi_option_disable(mi_option_mte);
}

mi_decl_hidden void _mi_bionic_locks_acquire(void) {
  mi_process_init();
  mi_subproc_t* const subproc = _mi_subproc_main();

  /*
   * Acquire internal locks in strict topological order to prevent lock
   * inversion with concurrent heap walks, thread-exit abandonment, and
   * meta/arena operations.
   */
  mi_lock_acquire(&_mi_process.subprocs_lock);
  mi_lock_acquire(&subproc->heaps_lock);
  for (mi_heap_t* heap = subproc->heaps; heap != NULL; heap = heap->next) {
    mi_lock_acquire(&heap->theaps_lock);
    mi_lock_acquire(&heap->os_abandoned_pages_lock);
    mi_lock_acquire(&heap->arena_pages_lock);
  }
  mi_lock_acquire(&subproc->arena_reserve_lock);
  mi_lock_acquire(&subproc->theap_meta_lock);
  mi_lock_acquire(&subproc->theap_detached_lock);
}

mi_decl_hidden void _mi_bionic_locks_release(void) {
  mi_subproc_t* const subproc = _mi_subproc_main();

  mi_lock_release(&subproc->theap_detached_lock);
  mi_lock_release(&subproc->theap_meta_lock);
  mi_lock_release(&subproc->arena_reserve_lock);

  mi_heap_t* tail = subproc->heaps;
  if (tail != NULL) {
    while (tail->next != NULL) {
      tail = tail->next;
    }
    for (mi_heap_t* heap = tail; heap != NULL; heap = heap->prev) {
      mi_lock_release(&heap->arena_pages_lock);
      mi_lock_release(&heap->os_abandoned_pages_lock);
      mi_lock_release(&heap->theaps_lock);
    }
  }
  mi_lock_release(&subproc->heaps_lock);
  mi_lock_release(&_mi_process.subprocs_lock);
}

mi_decl_hidden void _mi_bionic_fork_child(void) {
  _mi_fork_child();
}

mi_decl_hidden void _mi_bionic_purge(bool force_all) {
  if (!_mi_process.process_is_initialized) {
    return;
  }
  long prev_delay = mi_option_get(mi_option_purge_delay);
  const bool override_delay = (force_all && prev_delay < 0);
  if (override_delay) {
    mi_option_set(mi_option_purge_delay, 0);
  }
  mi_collect(true);
  if (override_delay) {
    mi_option_set(mi_option_purge_delay, prev_delay);
  }
}

typedef struct mi_bionic_iterate_ctx_s {
  uintptr_t base;
  uintptr_t end;
  void (*callback)(uintptr_t base, size_t size, void* arg);
  void* arg;
} mi_bionic_iterate_ctx_t;

static bool mi_cdecl mi_bionic_iterate_visitor(const mi_heap_t* heap,
                                               const mi_heap_area_t* area,
                                               void* block,
                                               size_t block_size,
                                               void* arg) {
  MI_UNUSED(heap);
  MI_UNUSED(area);
  if (block == NULL) {
    return true;
  }
  const mi_bionic_iterate_ctx_t* const ctx = (const mi_bionic_iterate_ctx_t*)arg;
  const uintptr_t untagged = mi_bionic_untag_addr((uintptr_t)block);
  if (untagged >= ctx->base && untagged < ctx->end) {
    ctx->callback((uintptr_t)block, block_size, ctx->arg);
  }
  return true;
}

mi_decl_hidden int _mi_bionic_malloc_iterate(
    uintptr_t base, size_t size,
    void (*callback)(uintptr_t base, size_t size, void* arg),
    void* arg) {
  if (!_mi_process.process_is_initialized || callback == NULL || size == 0) {
    return 0;
  }
  const uintptr_t untagged_base = mi_bionic_untag_addr(base);
  const uintptr_t end =
      (UINTPTR_MAX - untagged_base < size) ? UINTPTR_MAX : (untagged_base + size);
  if (untagged_base >= end) {
    return 0;
  }

  mi_bionic_iterate_ctx_t ctx = {
      .base = untagged_base,
      .end = end,
      .callback = callback,
      .arg = arg,
  };

  /*
   * Caller must hold malloc_disable(). mi_lock_t is re-entrant for the owning
   * thread, so acquiring heaps_lock / theaps_lock inside mi_heap_visit_blocks
   * is safe and allocation-free.
   */
  mi_subproc_t* const subproc = _mi_subproc_main();
  mi_lock(&subproc->heaps_lock) {
    for (mi_heap_t* heap = subproc->heaps; heap != NULL; heap = heap->next) {
      mi_heap_visit_blocks(heap, true /* visit_blocks */, &mi_bionic_iterate_visitor, &ctx);
    }
  }
  return 0;
}

static void mi_bionic_flush_current_theap_stats(void) {
  if (_mi_thread_is_initialized()) {
    /*
     * mimalloc v3 defers page-level allocated/freed accounting in page->xused
     * until page collection; collect(false) flushes the calling thread's
     * active pages into theap->stats and merges into heap->stats without
     * forcing expensive OS purges.
     */
    mi_collect(false);
  }
}

mi_decl_hidden void _mi_bionic_mallinfo_collect(size_t* out_committed,
                                                size_t* out_allocated,
                                                size_t* bin_sizes,
                                                size_t* bin_counts,
                                                size_t max_bins,
                                                size_t* out_huge_bytes) {
  if (!_mi_process.process_is_initialized) {
    if (out_committed != NULL) *out_committed = 0;
    if (out_allocated != NULL) *out_allocated = 0;
    if (out_huge_bytes != NULL) *out_huge_bytes = 0;
    if (bin_sizes != NULL && bin_counts != NULL) {
      for (size_t i = 0; i < max_bins; i++) {
        bin_sizes[i] = 0;
        bin_counts[i] = 0;
      }
    }
    return;
  }

  mi_bionic_flush_current_theap_stats();

  mi_stats_t_decl(stats);
  mi_subproc_stats_get(mi_subproc_main(), &stats);

  /*
   * Include any unmerged per-theap statistics from other live threads whose
   * churn has not yet crossed MI_DEFAULT_STATS_MERGE_THRESHOLD.
   */
  mi_subproc_t* const subproc = _mi_subproc_main();
  mi_lock(&subproc->heaps_lock) {
    for (mi_heap_t* heap = subproc->heaps; heap != NULL; heap = heap->next) {
      mi_theap_t* const self_theap = _mi_heap_theap_peek(heap);
      mi_lock(&heap->theaps_lock) {
        for (mi_theap_t* theap = heap->theaps; theap != NULL; theap = theap->hnext) {
          if (theap == self_theap) {
            continue;
          }
          const int64_t t_alloc =
              mi_atomic_loadi64_relaxed((_Atomic(int64_t)*)&theap->stats.allocated.current);
          stats.allocated.current += t_alloc;
          if (bin_sizes != NULL && bin_counts != NULL) {
            for (size_t i = 0; i < MI_BIN_HUGE; i++) {
              stats.malloc_bins[i].current += mi_atomic_loadi64_relaxed(
                  (_Atomic(int64_t)*)&theap->stats.malloc_bins[i].current);
            }
            stats.malloc_huge.current +=
                mi_atomic_loadi64_relaxed((_Atomic(int64_t)*)&theap->stats.malloc_huge.current);
          }
        }
      }
    }
  }

  const size_t allocated = (stats.allocated.current > 0) ? (size_t)stats.allocated.current : 0;
  size_t committed = (stats.committed.current > 0) ? (size_t)stats.committed.current : 0;
  if (committed < allocated) {
    committed = allocated;
  }

  if (out_allocated != NULL) *out_allocated = allocated;
  if (out_committed != NULL) *out_committed = committed;
  if (out_huge_bytes != NULL) {
    *out_huge_bytes = (stats.malloc_huge.current > 0) ? (size_t)stats.malloc_huge.current : 0;
  }
  if (bin_sizes != NULL && bin_counts != NULL) {
    const size_t limit = (max_bins < MI_BIN_HUGE) ? max_bins : MI_BIN_HUGE;
    for (size_t i = 0; i < limit; i++) {
      bin_sizes[i] = mi_stats_get_bin_size(i);
      bin_counts[i] =
          (stats.malloc_bins[i].current > 0) ? (size_t)stats.malloc_bins[i].current : 0;
    }
    for (size_t i = limit; i < max_bins; i++) {
      bin_sizes[i] = 0;
      bin_counts[i] = 0;
    }
  }
}

static void mi_cdecl mi_bionic_log_out(const char* msg, void* arg) {
  MI_UNUSED(arg);
  if (msg != NULL && msg[0] != '\0') {
    if (async_safe_write_log != NULL) {
      async_safe_write_log(ANDROID_LOG_INFO, "mimalloc", msg);
    } else {
      size_t len = 0;
      while (msg[len] != '\0') { len++; }
      (void)write(STDERR_FILENO, msg, len);
    }
  }
}

mi_decl_hidden void _mi_bionic_log_stats(void) {
  if (!_mi_process.process_is_initialized) {
    return;
  }
  mi_bionic_flush_current_theap_stats();
  mi_stats_print_out(&mi_bionic_log_out, NULL);
}

#endif  // defined(__BIONIC__)
