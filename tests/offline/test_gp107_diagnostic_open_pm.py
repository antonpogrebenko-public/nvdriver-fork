import os
from pathlib import Path
import re
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[2]
GPU_OWNER = ROOT / "kernel-open/nvidia/gpu_owner.c"


def extract_function(source: str, return_type: str, name: str) -> str:
    pattern = rf"(?m)^(?:static )?{re.escape(return_type)} {re.escape(name)}\([^;\n]*\)\n\{{[\s\S]*?\n\}}"
    match = re.search(pattern, source)
    assert match is not None, f"could not extract {return_type} {name} from {GPU_OWNER}"
    return match.group()


FIXTURE = r"""
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

struct mutex {
    bool locked;
};

struct completion {
    bool done;
};

typedef struct {
    int val;
} atomic_t;

struct wait_queue_head {
    int wakeups;
};

struct task_struct {
    int refs;
    int (*fn)(void *);
    void *data;
};

struct inode {
    int unused;
};

struct file {
    void *private_data;
};

struct miscdevice {
    int unused;
};

struct nv_rs_gpu_key {
    unsigned int id;
};

struct nv_rs_pci {
    int refs;
    int power_refs;
    bool suspended;
    bool runtime_suspended;
    bool pm_system_suspended;
    bool pm_resume_failed;
    bool restart_runtime;
    bool pm_resuming_current;
    bool quarantined;
    bool fail_power_get;
    int power_get_calls;
    int resume_calls;
    void (*on_power_get)(struct nv_rs_pci *pci);
    void (*on_power_put)(struct nv_rs_pci *pci);
    struct task_struct *pm_resuming_rt_task;
};

struct nv_rs_gpu_owner {
    struct nv_rs_pci *pci;
    void *gpu;
    struct mutex diagnostic_open;
    struct wait_queue_head diagnostic_wait;
    struct nv_rs_gpu_key key;
    struct miscdevice open_device;
    bool open_removing;
    struct mutex runtime_lock;
    struct completion runtime_ready;
    struct completion runtime_stop;
    struct completion runtime_stopped;
    struct completion runtime_gr_reset_done;
    struct completion runtime_hshub_done;
    struct mutex runtime_clock_lock;
    struct wait_queue_head runtime_wq;
    atomic_t runtime_starting;
    struct task_struct *runtime_task;
    bool gp107;
    bool runtime_started;
    bool runtime_parked;
    bool runtime_stop_req;
    bool runtime_stopping;
    bool runtime_draining;
    bool runtime_fast_tick;
    bool aer_recovering;
    atomic_t runtime_gr_reset_state;
    int runtime_gr_reset_rc;
    bool runtime_hshub_req;
    int runtime_hshub_rc;
    int runtime_error;
};

#define NV_RS_MAX_RUNTIME_OWNERS 4
#define READ_ONCE(x) (x)
#define WRITE_ONCE(x, v) ((x) = (v))
#define smp_load_acquire(p) (*(p))
#define smp_store_release(p, v) (*(p) = (v))
#define smp_mb__after_atomic() ((void)0)
#define IS_ERR(p) ((uintptr_t)(p) >= (uintptr_t)-4095)
#define PTR_ERR(p) ((int)(intptr_t)(p))
#define container_of(ptr, type, member) \
    ((type *)((char *)(ptr) - offsetof(type, member)))

static bool runtime_engines = true;
static struct mutex runtime_owner_lock;
static struct nv_rs_gpu_owner *nv_rs_runtime_owners[NV_RS_MAX_RUNTIME_OWNERS];
static struct task_struct *nv_rs_runtime_tasks[NV_RS_MAX_RUNTIME_OWNERS];

static struct nv_rs_gpu_owner *g_owner;
static struct task_struct g_worker_task;
static int g_first_open_calls;
static int g_worker_start_calls;
static int g_kthread_stops;
static int (*g_first_open_hook)(struct nv_rs_gpu_owner *owner);

static bool mutex_trylock(struct mutex *m)
{
    if (m->locked)
        return false;
    m->locked = true;
    return true;
}

static void mutex_lock(struct mutex *m)
{
    assert(!m->locked && "self-deadlock on mutex_lock");
    m->locked = true;
}

static void mutex_unlock(struct mutex *m)
{
    assert(m->locked);
    m->locked = false;
}

static int atomic_read(const atomic_t *a) { return a->val; }
static void atomic_inc(atomic_t *a) { a->val++; }
static void atomic_dec(atomic_t *a) { a->val--; }
static void atomic_set(atomic_t *a, int v) { a->val = v; }

static void init_completion(struct completion *c) { c->done = false; }
static void reinit_completion(struct completion *c) { c->done = false; }
static bool completion_done(const struct completion *c) { return c->done; }
static bool try_wait_for_completion(struct completion *c)
{
    if (!c->done)
        return false;
    c->done = false;
    return true;
}
static void wait_for_completion(struct completion *c) { assert(c->done); }
static void init_waitqueue_head(struct wait_queue_head *wq) { wq->wakeups = 0; }
static void wake_up_all(struct wait_queue_head *wq) { wq->wakeups++; }

static void get_task_struct(struct task_struct *t) { t->refs++; }
static void put_task_struct(struct task_struct *t) { assert(t->refs > 0); t->refs--; }
static int kthread_stop(struct task_struct *t)
{
    (void)t;
    g_kthread_stops++;
    return 0;
}

static int nv_rs_gpu_owner_runtime_start(struct nv_rs_gpu_owner *owner);

static struct nv_rs_pci *nv_rs_gpu_owner_pci_get(struct nv_rs_gpu_owner *owner)
{
    if (!owner || !owner->pci)
        return NULL;
    owner->pci->refs++;
    return owner->pci;
}

static void nv_rs_pci_put(struct nv_rs_pci *pci)
{
    if (!pci)
        return;
    assert(pci->refs > 0);
    pci->refs--;
}

static bool nv_rs_gp107_runtime_quarantined(struct nv_rs_pci *pci)
{
    return pci && pci->quarantined;
}

static bool nv_rs_pci_is_suspended(struct nv_rs_pci *pci)
{
    return pci->suspended;
}

static bool nv_rs_pci_is_pm_resuming_current(struct nv_rs_pci *pci)
{
    return pci->pm_resuming_current;
}

static bool nv_rs_pci_is_pm_resume_caller(struct nv_rs_pci *pci)
{
    return pci->pm_resuming_current;
}

static void nv_rs_pci_pm_resume_set_rt_task(struct nv_rs_pci *pci, struct task_struct *task)
{
    pci->pm_resuming_rt_task = task;
}

static bool nv_rs_gpu_pm_is_suspended(const void *gpu)
{
    const struct nv_rs_pci *pci = gpu;
    return pci && pci->pm_system_suspended;
}

static bool nv_rs_gpu_pm_is_runtime_suspended(const void *gpu)
{
    const struct nv_rs_pci *pci = gpu;
    return pci && pci->runtime_suspended;
}

static bool nv_rs_gpu_pm_has_resume_failed(const void *gpu)
{
    const struct nv_rs_pci *pci = gpu;
    return pci && pci->pm_resume_failed;
}

/* Models nv_rs_pci_power_get() -> pm_runtime_resume_and_get() ->
 * nv_rs_pmops_runtime_resume() (pci_driver.c) on the same thread. */
static int nv_rs_pci_power_get(struct nv_rs_pci *pci)
{
    pci->power_get_calls++;
    if (pci->on_power_get)
        pci->on_power_get(pci);
    if (pci->pm_resuming_current) {
        pci->power_refs++;
        return 0;
    }
    if (pci->fail_power_get)
        return -EIO;
    if (pci->runtime_suspended) {
        pci->resume_calls++;
        pci->suspended = false;
        if (pci->restart_runtime && runtime_engines) {
            int err;
            pci->pm_resuming_current = true;
            err = nv_rs_gpu_owner_runtime_start(g_owner);
            pci->pm_resuming_current = false;
            if (err) {
                /* nv_rs_pmops_runtime_resume rolls back to D3hot and returns -EIO. */
                pci->suspended = true;
                return -EIO;
            }
        }
        pci->runtime_suspended = false;
        pci->pm_system_suspended = false;
        pci->pm_resume_failed = false;
    }
    if (pci->suspended)
        return -EIO;
    pci->power_refs++;
    return 0;
}

static void nv_rs_pci_power_put(struct nv_rs_pci *pci)
{
    assert(pci->power_refs > 0);
    if (pci->on_power_put)
        pci->on_power_put(pci);
    pci->power_refs--;
}

static void nv_rs_open_trace(const char *where) { (void)where; }

/* Models nv_rs_gpu_first_open() -> lease.with_open_power() -> nv_rs_pci_power_get(). */
static int nv_rs_gpu_first_open(const struct nv_rs_gpu_key *key)
{
    int err;
    assert(key == &g_owner->key);
    g_first_open_calls++;
    err = nv_rs_pci_power_get(g_owner->pci);
    if (err)
        return err;
    if (g_first_open_hook)
        err = g_first_open_hook(g_owner);
    nv_rs_pci_power_put(g_owner->pci);
    return err;
}

static int runtime_kthread_fn(void *data)
{
    struct nv_rs_gpu_owner *owner = data;
    g_worker_start_calls++;
    owner->runtime_parked = true;
    owner->runtime_error = 0;
    owner->runtime_ready.done = true;
    return 0;
}

static struct task_struct *kthread_create(int (*fn)(void *), void *data, const char *fmt, int slot)
{
    (void)fmt;
    (void)slot;
    memset(&g_worker_task, 0, sizeof(g_worker_task));
    g_worker_task.fn = fn;
    g_worker_task.data = data;
    return &g_worker_task;
}

static void wake_up_process(struct task_struct *task)
{
    (void)task->fn(task->data);
}
"""


CHECKS = r"""
static int g_outer_power_put_checked;

static void reset_state(struct nv_rs_gpu_owner *owner, struct nv_rs_pci *pci)
{
    memset(owner, 0, sizeof(*owner));
    memset(pci, 0, sizeof(*pci));
    memset(nv_rs_runtime_owners, 0, sizeof(nv_rs_runtime_owners));
    memset(nv_rs_runtime_tasks, 0, sizeof(nv_rs_runtime_tasks));
    runtime_owner_lock.locked = false;
    runtime_engines = true;
    pci->refs = 1;
    owner->pci = pci;
    owner->gpu = pci;
    owner->gp107 = true;
    g_owner = owner;
    g_first_open_calls = 0;
    g_worker_start_calls = 0;
    g_kthread_stops = 0;
    g_first_open_hook = NULL;
    g_outer_power_put_checked = 0;
}

static int call_open_gpu(struct nv_rs_gpu_owner *owner)
{
    struct inode inode = { 0 };
    struct file file = { .private_data = owner ? &owner->open_device : NULL };
    return open_gpu(&inode, &file);
}

static int hook_verify_startup_excluded(struct nv_rs_gpu_owner *owner)
{
    /* Legacy first-open runs with diagnostic_open held and the device
     * already powered active, so concurrent worker startup must be excluded. */
    assert(owner->diagnostic_open.locked);
    assert(!owner->pci->runtime_suspended);
    assert(owner->pci->power_refs == 2); /* 1 from open_gpu, 1 from with_open_power */
    assert(nv_rs_gpu_owner_runtime_start(owner) == -EBUSY);
    assert(g_worker_start_calls == 0);
    return 0;
}

static void hook_verify_diag_unlocked_before_outer_power_put(struct nv_rs_pci *pci)
{
    if (pci->power_refs == 1) {
        assert(!g_owner->diagnostic_open.locked);
        g_outer_power_put_checked++;
    }
}

static int hook_verify_non_gp107_first_open(struct nv_rs_gpu_owner *owner)
{
    assert(owner->diagnostic_open.locked);
    assert(owner->pci->power_refs == 1); /* only from with_open_power */
    return 0;
}

static void hook_set_removing_during_resume(struct nv_rs_pci *pci)
{
    (void)pci;
    g_owner->open_removing = true;
}

static void hook_set_draining_during_resume(struct nv_rs_pci *pci)
{
    (void)pci;
    g_owner->runtime_draining = true;
}

static void hook_lock_diag_during_resume(struct nv_rs_pci *pci)
{
    (void)pci;
    g_owner->diagnostic_open.locked = true;
}

static void hook_quarantine_during_resume(struct nv_rs_pci *pci)
{
    pci->quarantined = true;
}

static void hook_set_aer_during_resume(struct nv_rs_pci *pci)
{
    (void)pci;
    g_owner->aer_recovering = true;
}

int main(void)
{
    struct nv_rs_gpu_owner owner;
    struct nv_rs_pci pci;
    int rc;

    /* 1. Core regression (item 6): after runtime suspend with RESTART_RUNTIME,
     * runtime_started=false and stopping=true with retired worker completion
     * ready. open_gpu() must take the power reference BEFORE diagnostic_open
     * so runtime_start() succeeds instead of failing trylock -> -EBUSY -> -EIO. */
    reset_state(&owner, &pci);
    pci.suspended = true;
    pci.runtime_suspended = true;
    pci.restart_runtime = true;
    pci.on_power_put = hook_verify_diag_unlocked_before_outer_power_put;
    owner.runtime_started = false;
    owner.runtime_stopping = true;
    owner.runtime_stopped.done = true;
    g_worker_task.refs = 1;
    owner.runtime_task = &g_worker_task;

    rc = call_open_gpu(&owner);
    assert(rc == 0);
    assert(owner.runtime_started);
    assert(!owner.runtime_stopping);
    assert(!pci.runtime_suspended);
    assert(pci.resume_calls == 1);
    assert(g_worker_start_calls == 1);
    assert(g_kthread_stops == 1);
    assert(g_first_open_calls == 0); /* reused restarted runtime worker */
    assert(!owner.diagnostic_open.locked);
    assert(!owner.runtime_lock.locked);
    assert(pci.power_refs == 0);
    assert(pci.refs == 1);
    assert(g_outer_power_put_checked >= 1);

    /* 2. Runtime-suspended WITHOUT RESTART_RUNTIME: resumes to D0 first, then
     * takes diagnostic_open and runs nv_rs_gpu_first_open while keeping the
     * power reference active and concurrent runtime_start excluded until
     * first-open returns and diagnostic_open is released. */
    reset_state(&owner, &pci);
    pci.suspended = true;
    pci.runtime_suspended = true;
    pci.restart_runtime = false;
    pci.on_power_put = hook_verify_diag_unlocked_before_outer_power_put;
    owner.runtime_started = false;
    g_first_open_hook = hook_verify_startup_excluded;

    rc = call_open_gpu(&owner);
    assert(rc == 0);
    assert(pci.resume_calls == 1);
    assert(g_first_open_calls == 1);
    assert(g_worker_start_calls == 0);
    assert(!owner.diagnostic_open.locked);
    assert(!owner.runtime_lock.locked);
    assert(pci.power_refs == 0);
    assert(pci.refs == 1);
    assert(g_outer_power_put_checked == 1);

    /* 3. Pre-checks: NULL device, open_removing, runtime_draining, missing PCI,
     * quarantine, pending stop, AER recovery, and system suspend return early
     * with the preserved error ordering without waking a suspended device. */
    assert(call_open_gpu(NULL) == -ENODEV);

    reset_state(&owner, &pci);
    pci.suspended = true;
    pci.runtime_suspended = true;
    owner.open_removing = true;
    owner.runtime_draining = true;
    assert(call_open_gpu(&owner) == -ENODEV);
    assert(pci.power_get_calls == 0 && pci.power_refs == 0 && pci.refs == 1);

    reset_state(&owner, &pci);
    pci.suspended = true;
    pci.runtime_suspended = true;
    owner.runtime_draining = true;
    pci.quarantined = true;
    assert(call_open_gpu(&owner) == -EBUSY);
    assert(pci.power_get_calls == 0 && pci.power_refs == 0 && pci.refs == 1);

    reset_state(&owner, &pci);
    owner.pci = NULL;
    assert(call_open_gpu(&owner) == -ENODEV);
    assert(pci.power_get_calls == 0 && pci.power_refs == 0 && pci.refs == 1);

    reset_state(&owner, &pci);
    pci.suspended = true;
    pci.runtime_suspended = true;
    pci.quarantined = true;
    owner.aer_recovering = true;
    assert(call_open_gpu(&owner) == -EIO);
    assert(pci.power_get_calls == 0 && pci.power_refs == 0 && pci.refs == 1);

    reset_state(&owner, &pci);
    pci.suspended = true;
    pci.runtime_suspended = true;
    owner.runtime_stopping = true;
    owner.runtime_stopped.done = false;
    assert(call_open_gpu(&owner) == -EBUSY);
    assert(pci.power_get_calls == 0 && pci.power_refs == 0 && pci.refs == 1);

    reset_state(&owner, &pci);
    pci.suspended = true;
    pci.runtime_suspended = true;
    owner.aer_recovering = true;
    assert(call_open_gpu(&owner) == -EBUSY);
    assert(pci.power_get_calls == 0 && pci.power_refs == 0 && pci.refs == 1);

    reset_state(&owner, &pci);
    pci.suspended = true;
    pci.pm_system_suspended = true;
    pci.pm_resume_failed = false;
    assert(call_open_gpu(&owner) == -EBUSY);
    assert(pci.power_get_calls == 0 && pci.power_refs == 0 && pci.refs == 1);

    /* 4. Failed system resume reconciled to RPM_SUSPENDED retries via power_get. */
    reset_state(&owner, &pci);
    pci.suspended = true;
    pci.runtime_suspended = true;
    pci.pm_system_suspended = true;
    pci.pm_resume_failed = true;
    pci.restart_runtime = true;
    assert(call_open_gpu(&owner) == 0);
    assert(pci.resume_calls == 1);
    assert(owner.runtime_started);
    assert(!pci.pm_system_suspended && !pci.pm_resume_failed);
    assert(pci.power_refs == 0 && pci.refs == 1);

    /* 5. Power-get failure returns error without locking or leaking refs. */
    reset_state(&owner, &pci);
    pci.fail_power_get = true;
    assert(call_open_gpu(&owner) == -EIO);
    assert(!owner.diagnostic_open.locked);
    assert(g_first_open_calls == 0);
    assert(pci.power_refs == 0 && pci.refs == 1);

    /* 6. State transitions racing with nv_rs_pci_power_get are rechecked
     * under diagnostic_open and release power and PCI references cleanly. */
    reset_state(&owner, &pci);
    pci.on_power_get = hook_set_removing_during_resume;
    assert(call_open_gpu(&owner) == -ENODEV);
    assert(g_first_open_calls == 0);
    assert(!owner.diagnostic_open.locked && !owner.runtime_lock.locked);
    assert(pci.power_refs == 0 && pci.refs == 1);

    reset_state(&owner, &pci);
    pci.on_power_get = hook_set_draining_during_resume;
    assert(call_open_gpu(&owner) == -EBUSY);
    assert(g_first_open_calls == 0);
    assert(!owner.diagnostic_open.locked && !owner.runtime_lock.locked);
    assert(pci.power_refs == 0 && pci.refs == 1);

    reset_state(&owner, &pci);
    pci.on_power_get = hook_lock_diag_during_resume;
    assert(call_open_gpu(&owner) == -EBUSY);
    assert(g_first_open_calls == 0);
    assert(owner.diagnostic_open.locked); /* held by racing caller, not unlocked by us */
    assert(pci.power_refs == 0 && pci.refs == 1);
    owner.diagnostic_open.locked = false;

    reset_state(&owner, &pci);
    pci.on_power_get = hook_quarantine_during_resume;
    assert(call_open_gpu(&owner) == -EIO);
    assert(g_first_open_calls == 0);
    assert(!owner.diagnostic_open.locked && !owner.runtime_lock.locked);
    assert(pci.power_refs == 0 && pci.refs == 1);

    reset_state(&owner, &pci);
    pci.on_power_get = hook_set_aer_during_resume;
    assert(call_open_gpu(&owner) == -EBUSY);
    assert(g_first_open_calls == 0);
    assert(!owner.diagnostic_open.locked && !owner.runtime_lock.locked);
    assert(pci.power_refs == 0 && pci.refs == 1);

    /* 7. Non-GP107 behaviour is unchanged: open_gpu() does not acquire a power
     * reference ahead of diagnostic_open. */
    reset_state(&owner, &pci);
    owner.gp107 = false;
    owner.runtime_started = true;
    assert(call_open_gpu(&owner) == 0);
    assert(pci.power_get_calls == 0);
    assert(g_first_open_calls == 0);
    assert(!owner.diagnostic_open.locked);
    assert(pci.power_refs == 0 && pci.refs == 1);

    reset_state(&owner, &pci);
    owner.gp107 = false;
    owner.diagnostic_open.locked = true;
    assert(call_open_gpu(&owner) == -EBUSY);
    assert(pci.power_get_calls == 0);
    assert(pci.power_refs == 0 && pci.refs == 1);
    owner.diagnostic_open.locked = false;

    reset_state(&owner, &pci);
    owner.gp107 = false;
    g_first_open_hook = hook_verify_non_gp107_first_open;
    assert(call_open_gpu(&owner) == 0);
    assert(g_first_open_calls == 1);
    assert(pci.power_get_calls == 1);
    assert(!owner.diagnostic_open.locked);
    assert(pci.power_refs == 0 && pci.refs == 1);

    return 0;
}
"""


class Gp107DiagnosticOpenPmTest(unittest.TestCase):
    def test_gp107_diagnostic_open_runtime_pm_resume_ordering(self):
        source = GPU_OWNER.read_text()
        extracted = "\n\n".join((
            extract_function(source, "bool", "nv_rs_gpu_owner_trylock_diagnostic_open"),
            extract_function(source, "void", "nv_rs_gpu_owner_unlock_diagnostic_open"),
            extract_function(source, "bool", "nv_rs_gpu_owner_runtime_reclaim_locked"),
            extract_function(source, "int", "nv_rs_gpu_owner_runtime_start"),
            extract_function(source, "bool", "nv_rs_runtime_stop_pending"),
            extract_function(source, "int", "open_gpu_locked"),
            extract_function(source, "int", "open_gpu"),
        ))
        out = ROOT / "target/pci-bridge"
        out.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory() as tmp, tempfile.TemporaryDirectory(dir=out) as work:
            src = Path(tmp) / "gp107-diagnostic-open-pm.c"
            binary = Path(work) / "gp107-diagnostic-open-pm"
            src.write_text("\n".join((FIXTURE, extracted, CHECKS)))
            subprocess.run(
                [os.environ.get("CC", "cc"), "-std=c11", "-Wall", "-Wextra", "-Werror", src, "-o", binary],
                check=True,
            )
            subprocess.run([binary], check=True, timeout=5)


if __name__ == "__main__":
    unittest.main()
