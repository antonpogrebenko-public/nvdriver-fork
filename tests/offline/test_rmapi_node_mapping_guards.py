"""Host fixtures for the mapping and page-pool guards in kernel-open/nvidia/rmapi_node.c.

Each test cuts one function out of the driver source and compiles it against a small mock of the
kernel calls it makes, the way test_rmapi_workqueues.py does.
"""

import os
from pathlib import Path
import re
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[2]
SOURCE = ROOT / "kernel-open/nvidia/rmapi_node.c"


def function(name):
    """The definition of `name` in rmapi_node.c, from its first line to its closing brace."""
    source = SOURCE.read_text()
    found = re.search(
        rf"(?m)^(?:static )?(?:noinline )?[A-Za-z_][\w \*]*?\b{name}\([^;{{]*\)\n\{{[\s\S]*?\n\}}\n",
        source,
    )
    if not found:
        raise AssertionError(f"{name} not found in {SOURCE}")
    return found.group()


def run_fixture(test, name, *parts):
    out = ROOT / "target/rmapi-node-mapping-guards"
    out.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=out) as work:
        src = Path(work) / f"{name}.c"
        binary = Path(work) / name
        src.write_text("\n".join(parts))
        subprocess.run(
            [os.environ.get("CC", "cc"), "-std=gnu11", "-Wall", "-Wextra", "-Werror",
             "-Wno-unused-function", "-Wno-unused-parameter", str(src), "-o", str(binary)],
            check=True,
        )
        result = subprocess.run([str(binary)], capture_output=True, text=True, timeout=10)
        test.assertEqual(result.returncode, 0, result.stdout + result.stderr)


COMMON = r"""
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef uint64_t u64;
typedef uint32_t u32;
typedef int32_t s32;
typedef uint8_t u8;
#define U64_MAX UINT64_MAX
#define PAGE_SHIFT 12
#define PAGE_SIZE 4096UL
#define CHECK(cond) do { if (!(cond)) { fprintf(stderr, "%s:%d: %s\n", __func__, __LINE__, #cond); exit(1); } } while (0)

struct mutex { int held; };
static void mutex_lock(struct mutex *lock) { CHECK(!lock->held); lock->held = 1; }
static void mutex_unlock(struct mutex *lock) { CHECK(lock->held); lock->held = 0; }
"""


POOL_FIXTURE = r"""
struct page { int refs; int pooled; int freed; };
static struct mutex nv_rs_sysmem_pool_lock;
static u64 pool_len;
static int page_ref_count(const struct page *page) { return page->refs; }
static u64 nv_rs_sysmem_pool_len(void) { return pool_len; }
static bool nv_rs_sysmem_pool_push(void *ptr)
{
    struct page *page = ptr;

    CHECK(nv_rs_sysmem_pool_lock.held);
    page->pooled++;
    pool_len++;
    return true;
}
static void nv_rs_rmapi_free_page_array(struct page **pages, u64 count)
{
    u64 i;

    CHECK(!nv_rs_sysmem_pool_lock.held);
    for (i = 0; i < count; i++)
        pages[i]->freed++;
}
"""

POOL_CHECKS = r"""
#define PAGES 8
static void run(int shared_index, int retain_mb, u64 expect_pooled)
{
    struct page store[PAGES];
    struct page *pages[PAGES];
    u64 pooled = 0;
    int i;

    pool_len = 0;
    for (i = 0; i < PAGES; i++) {
        store[i] = (struct page){ .refs = 1 };
        pages[i] = &store[i];
    }
    if (shared_index >= 0)
        store[shared_index].refs = 2; /* a pipe or an I/O still holds it */
    nv_rs_sysmem_pool_push_pages(pages, PAGES, retain_mb);
    for (i = 0; i < PAGES; i++) {
        /* every page leaves exactly one way */
        CHECK(store[i].pooled + store[i].freed == 1);
        /* a page somebody else still holds is never handed to the next client */
        CHECK(store[i].refs == 1 || !store[i].pooled);
        pooled += store[i].pooled;
    }
    CHECK(pooled == expect_pooled);
}

int main(void)
{
    run(-1, -1, PAGES);       /* nobody else: all pooled, as before */
    run(-1, 0, 0);            /* retention off: none pooled */
    run(PAGES - 1, -1, 0);    /* the first page pushed is shared */
    run(5, -1, 2);            /* pages 7 and 6 pooled, 5 and below released */
    run(0, -1, PAGES - 1);    /* only the last one pushed is shared */
    return 0;
}
"""


SCATTER_FIXTURE = r"""
#define NV_RS_RMAPI_MAX_GPUS 4
#define NV_RS_STATUS_INVALID_ARGUMENT 0x1f
#define NV_RS_STATUS_STATE_IN_USE 0x19
#define NV_RS_STATUS_NO_MEMORY 0x51
struct nv_rs_extent { u64 base, last; };
struct nv_rs_io_scatter { u32 count; };
struct nv_rs_rmapi_file { u64 owner; int gpu; unsigned int generation; };
struct file { struct nv_rs_rmapi_file *private_data; int refs; };
struct nv_rs_rmapi_gpu_node { bool pascal_userd_gpu; };
static struct nv_rs_rmapi_gpu_node nv_rs_rmapi_gpu_nodes[NV_RS_RMAPI_MAX_GPUS];
static struct mutex nv_rs_rmapi_alloc_lock;
static struct nv_rs_rmapi_file the_context = { .owner = 7, .gpu = 1 };
static struct file the_file = { .private_data = &the_context };
static bool runtime_engines;
static unsigned built, inserted;
static struct nv_rs_io_scatter the_scatter;

static struct file *fget(s32 fd) { CHECK(fd == 3); the_file.refs++; return &the_file; }
static void fput(struct file *file) { CHECK(file->refs > 0); file->refs--; }
static bool nv_rs_is_gpu_file(const struct file *file) { return file == &the_file; }
static bool nv_rs_rmapi_context_on_gpu(const struct nv_rs_rmapi_file *context, u32 gpu_id)
{
    return context == &the_context && gpu_id == 0x100;
}
static bool nv_rs_runtime_engines(void) { return runtime_engines; }
static bool nv_rs_dyn_bar1_file_busy(struct nv_rs_rmapi_file *context) { return false; }
static u32 nv_rs_build_bar1_scatter(const struct nv_rs_rmapi_file *context, u64 bar1_base,
                                    const struct nv_rs_extent *extents, size_t count,
                                    struct nv_rs_io_scatter **out_sc, u64 *out_total,
                                    u64 *out_first)
{
    built++;
    *out_sc = &the_scatter;
    *out_total = 2 * PAGE_SIZE;
    *out_first = 0xb0000000ULL;
    return 0;
}
static int nv_rs_file_map_insert_io_scatter(u64 owner, void *sc, u64 bytes, u32 prot, u32 caching)
{
    CHECK(owner == 7 && sc == &the_scatter && nv_rs_rmapi_alloc_lock.held);
    inserted++;
    return 0;
}
static void kvfree(void *ptr) { CHECK(!"the scatter was handed to the file"); }
"""

SCATTER_CHECKS = r"""
int main(void)
{
    struct nv_rs_extent extents[2] = { { 0, 4095 }, { 8192, 12287 } };
    u64 address = 0;

    /* GSP-era and Volta GPUs, and Pascal without the runtime: mapped as before */
    nv_rs_rmapi_gpu_nodes[1].pascal_userd_gpu = false;
    runtime_engines = true;
    CHECK(nv_rs_rmapi_os_map_video_scatter(0x100, 0, extents, 2, 3, &address) == 0);
    CHECK(address == 0xb0000000ULL && built == 1 && inserted == 1 && the_file.refs == 0);
    nv_rs_rmapi_gpu_nodes[1].pascal_userd_gpu = true;
    runtime_engines = false;
    CHECK(nv_rs_rmapi_os_map_video_scatter(0x100, 0, extents, 2, 3, &address) == 0);
    CHECK(built == 2 && inserted == 2 && the_file.refs == 0);

    /* a Pascal GPU in the legacy runtime: refused like the one-extent and dynamic paths, whether
     * or not the Rust side still has a live engine for it */
    runtime_engines = true;
    address = 0;
    CHECK(nv_rs_rmapi_os_map_video_scatter(0x100, 0, extents, 2, 3, &address) == 0x56);
    CHECK(address == 0 && built == 2 && inserted == 2 && the_file.refs == 0);
    return 0;
}
"""


MAP_VA_FIXTURE = r"""
#define NV_RS_STATUS_INVALID_ARGUMENT 0x1f
struct nv_rs_rmapi_alloc { u64 count; bool external_dma; void *kernel; };
static struct mutex nv_rs_rmapi_alloc_lock;
static u8 backing[2 * 4096];
static struct nv_rs_rmapi_alloc paged = { .count = 2 };
/* as registered: a bare header, no page array behind it */
static struct nv_rs_rmapi_alloc external = { .count = 2, .external_dma = true };

static struct nv_rs_rmapi_alloc *nv_rs_rmapi_alloc_find(u64 token)
{
    CHECK(nv_rs_rmapi_alloc_lock.held);
    return token == 1 ? &paged : token == 2 ? &external : NULL;
}
static u32 nv_rs_rmapi_alloc_ensure_kernel_locked(struct nv_rs_rmapi_alloc *alloc)
{
    /* the real one vmaps alloc->pages[0..count) */
    CHECK(!alloc->external_dma);
    alloc->kernel = backing;
    return 0;
}
"""

MAP_VA_CHECKS = r"""
int main(void)
{
    u64 address = 0;

    CHECK(nv_rs_rmapi_os_kernel_map_va(1, 4096, 16, &address) == 0);
    CHECK(address == (u64)(uintptr_t)(backing + 4096));
    CHECK(nv_rs_rmapi_os_kernel_map_va(1, 8192, 1, &address) == NV_RS_STATUS_INVALID_ARGUMENT);
    CHECK(nv_rs_rmapi_os_kernel_map_va(3, 0, 16, &address) == NV_RS_STATUS_INVALID_ARGUMENT);
    address = 0;
    CHECK(nv_rs_rmapi_os_kernel_map_va(2, 0, 16, &address) == NV_RS_STATUS_INVALID_ARGUMENT);
    CHECK(address == 0 && !external.kernel && !nv_rs_rmapi_alloc_lock.held);
    return 0;
}
"""


class RmapiNodeMappingGuards(unittest.TestCase):
    def test_kernel_va_mapping_refuses_an_external_dma_record(self):
        run_fixture(self, "kernel-map-va", COMMON, MAP_VA_FIXTURE,
                    function("nv_rs_rmapi_os_kernel_map_va"), MAP_VA_CHECKS)

    def test_scatter_video_mapping_is_refused_on_a_pascal_runtime_gpu(self):
        run_fixture(self, "map-video-scatter", COMMON, SCATTER_FIXTURE,
                    function("nv_rs_rmapi_os_map_video_scatter"), SCATTER_CHECKS)

    def test_pool_never_takes_a_page_with_another_holder(self):
        run_fixture(self, "sysmem-pool", COMMON, POOL_FIXTURE,
                    function("nv_rs_sysmem_pool_push_pages"), POOL_CHECKS)


if __name__ == "__main__":
    unittest.main()
