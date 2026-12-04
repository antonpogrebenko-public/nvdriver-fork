"""Offline validity-transition checks using the live GP102 hwmon publisher."""

from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


class Gp102TelemetryTests(unittest.TestCase):
    def test_fault_clears_stale_samples_and_recovery_revalidates(self):
        source = (ROOT / "kernel-open/nvidia/hwmon_adapter.c").read_text()
        start = source.index("void nv_rs_hwmon_update_gp10x_telemetry(")
        end = source.index("\nvoid ", start + 1)
        definitions = "\n".join(
            line for line in (ROOT / "kernel-open/nvidia/hwmon_adapter.h").read_text().splitlines()
            if line.startswith("#define NV_RS_HWMON_VALID_")
        )
        fixture = r'''
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
typedef uint32_t u32;
typedef int64_t s64;
#define U32_MAX UINT32_MAX
#define NV_RS_HWMON_MAX_GPUS 3
#define READ_ONCE(x) (x)
#define smp_rmb() ((void)0)
#define atomic_read(p) (*(p))
#define atomic_set(p, v) (*(p) = (v))
#define atomic64_set(p, v) (*(p) = (v))
#define spin_lock_irqsave(p, flags) do { assert(!*(p)); *(p) = 1; (flags) = 0; } while (0)
#define spin_unlock_irqrestore(p, flags) do { assert(*(p)); *(p) = 0; (void)(flags); } while (0)
struct nv_rs_hwmon_slot {
    bool in_use;
    u32 gpu_id;
    int sample_lock, valid_mask, volt_mv, gpc_mhz;
    uint64_t mirror_seq;
    s64 power_uw;
};
static struct nv_rs_hwmon_slot nv_rs_hwmon_slots[NV_RS_HWMON_MAX_GPUS];
'''
        assertions = r'''
int main(void) {
    struct nv_rs_hwmon_slot *target = &nv_rs_hwmon_slots[1];
    u32 unrelated = NV_RS_HWMON_VALID_TEMP | NV_RS_HWMON_VALID_MEM_CLK |
                    NV_RS_HWMON_VALID_POWER_CAP;
    u32 telemetry = NV_RS_HWMON_VALID_POWER | NV_RS_HWMON_VALID_VOLT |
                    NV_RS_HWMON_VALID_GPC_CLK;
    nv_rs_hwmon_slots[0].gpu_id = 7; /* An unpublished slot must be skipped. */
    target->in_use = true;
    target->gpu_id = 7;
    target->valid_mask = unrelated;
    nv_rs_hwmon_slots[2].in_use = true;
    nv_rs_hwmon_slots[2].gpu_id = 8;
    nv_rs_hwmon_slots[2].valid_mask = unrelated | telemetry;
    nv_rs_hwmon_update_gp10x_telemetry(7, 250000, 1062500, 1961);
    assert(target->valid_mask == (int)(unrelated | telemetry));
    assert(target->power_uw == 250000000 && target->volt_mv == 1062);
    assert(target->gpc_mhz == 1961 && target->mirror_seq == 1);
    nv_rs_hwmon_update_gp10x_telemetry(7, 0, 0, 0);
    assert(target->valid_mask == (int)unrelated);
    assert(!target->power_uw && !target->volt_mv && !target->gpc_mhz);
    assert(target->mirror_seq == 2 && !target->sample_lock);
    nv_rs_hwmon_update_gp10x_telemetry(7, 125000, 900000, 1582);
    assert(target->valid_mask == (int)(unrelated | telemetry));
    nv_rs_hwmon_update_gp10x_telemetry(7, 0, 0, U32_MAX);
    assert(target->valid_mask == (int)(unrelated | NV_RS_HWMON_VALID_GPC_CLK));
    assert(target->gpc_mhz == 1582 && target->mirror_seq == 4);
    nv_rs_hwmon_update_gp10x_telemetry(99, 1, 1, 1);
    assert(target->mirror_seq == 4);
    assert(!nv_rs_hwmon_slots[0].mirror_seq && !nv_rs_hwmon_slots[2].mirror_seq);
    assert(nv_rs_hwmon_slots[2].valid_mask == (int)(unrelated | telemetry));
    return 0;
}
'''
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)
            (path / "test.c").write_text(definitions + fixture + source[start:end] + assertions)
            subprocess.run(["cc", "-std=c11", "-Wall", "-Wextra", "-Werror",
                            str(path / "test.c"), "-o", str(path / "test")], check=True)
            subprocess.run([str(path / "test")], check=True)


if __name__ == "__main__":
    unittest.main()
