/* Host-fixture behavioral tests for kernel-open/nvidia/hwmon_adapter.c.
 * Exercises the freshness semantics of the corrected implementation
 * without a GPU or a loaded module: successful equal temperatures, first
 * and repeated acquisition errors, partial samples without temperature,
 * recovery, passive-mirror expiry, cold retry throttling, a concurrent
 * mirror publication racing a failed poll, and preservation of static
 * limit attributes.
 *
 * Build (host):  cc -std=gnu11 -Itests/hwmon-mock tests/hwmon-mock/fixture.c -o hwmon-fixture
 * Run:           ./hwmon-fixture
 */
#include <stdio.h>

#include "linux/linux_mock.h"
#include "../../kernel-open/nvidia/hwmon_adapter.c"

static struct hwmon_device_mock mock_hwmon;
static struct device mock_dev;
#if IS_ENABLED(CONFIG_HWMON)
static struct nv_rs_hwmon_sample mock_sample;
static int mock_poll_rc;
static int mock_poll_calls;
static int mock_poll_publishes;        /* fresh mirror temperature inside the poll */
static int mock_poll_publishes_limits; /* limits-only mirror inside the poll */
static int mock_poll_publishes_power;  /* power-only mirror inside the poll */
static int mock_fail_with_data;        /* failed poll still fills the sample */
static void (*mock_on_unregister)(void);
static void (*mock_on_poll)(void);

static int mock_rmapi_lock_calls;
static int mock_rmapi_lock_depth;

void nv_rs_rmapi_node_lock(void) { mock_rmapi_lock_calls++; mock_rmapi_lock_depth++; }
void nv_rs_rmapi_node_unlock(void) { assert(mock_rmapi_lock_depth > 0); mock_rmapi_lock_depth--; }

int nv_rs_ga10x_hwmon_poll(u32 gpu_id, struct nv_rs_hwmon_sample *out)
{
    mock_poll_calls++;
    if (mock_on_poll)
        mock_on_poll();
    /* No artificial clock advance: publications made from inside the
     * poll happen in the same jiffy as the poll start, exercising the
     * per-channel publication-sequence ordering. */
    if (mock_poll_publishes) {
        struct nv_rs_hwmon_sample m;
        memset(&m, 0, sizeof(m));
        m.temp_mc = 42000;
        m.valid_mask = NV_RS_HWMON_VALID_TEMP;
        nv_rs_hwmon_update_sample(gpu_id, &m);
    }
    if (mock_poll_publishes_limits) {
        struct nv_rs_hwmon_sample m;
        memset(&m, 0, sizeof(m));
        m.power_cap_uw = 250000000u;
        m.valid_mask = NV_RS_HWMON_VALID_POWER_CAP;
        nv_rs_hwmon_update_sample(gpu_id, &m);
    }
    if (mock_poll_publishes_power) {
        struct nv_rs_hwmon_sample m;
        memset(&m, 0, sizeof(m));
        m.power_uw = 28000000u;
        m.valid_mask = NV_RS_HWMON_VALID_POWER;
        nv_rs_hwmon_update_sample(gpu_id, &m);
    }
    /* A failed acquisition carries no trustworthy sample data; the
     * fail-with-data flag models a broken provider that does. */
    if (mock_poll_rc == 0 || mock_fail_with_data)
        *out = mock_sample;
    return mock_poll_rc;
}

struct device *hwmon_device_register_with_info(struct device *dev, const char *name,
        const void *drvdata, const struct hwmon_chip_info *chip,
        const struct attribute_group *const *groups)
{
    (void)name; (void)chip; (void)groups;
    mock_hwmon.registered = 1;
    dev_set_drvdata(dev, (void *)drvdata);
    return (struct device *)&mock_hwmon;
}

void hwmon_device_unregister(struct device *hwmon)
{
    (void)hwmon;
    if (mock_on_unregister)
        mock_on_unregister();
    mock_hwmon.registered = 0;
}

static long read_temp(void)
{
    long val = 0;
    int rc = nv_rs_hwmon_read(&mock_dev, hwmon_temp, hwmon_temp_input, 0, &val);
    return rc ? rc : val;
}

static long read_power(void)
{
    long val = 0;
    int rc = nv_rs_hwmon_read(&mock_dev, hwmon_power, hwmon_power_average, 0, &val);
    return rc ? rc : val;
}

static long read_temp_max(void)
{
    long val = 0;
    int rc = nv_rs_hwmon_read(&mock_dev, hwmon_temp, hwmon_temp_max, 0, &val);
    return rc ? rc : val;
}

static long read_temp_crit(void)
{
    long val = 0;
    int rc = nv_rs_hwmon_read(&mock_dev, hwmon_temp, hwmon_temp_crit, 0, &val);
    return rc ? rc : val;
}

static long read_power_cap(void)
{
    long val = 0;
    int rc = nv_rs_hwmon_read(&mock_dev, hwmon_power, hwmon_power_cap, 0, &val);
    return rc ? rc : val;
}

static void sample_temp(int mc)
{
    memset(&mock_sample, 0, sizeof(mock_sample));
    mock_sample.temp_mc = mc;
    mock_sample.valid_mask = NV_RS_HWMON_VALID_TEMP;
}

static void sample_power_only(void)
{
    memset(&mock_sample, 0, sizeof(mock_sample));
    mock_sample.power_uw = 28000000u;
    mock_sample.valid_mask = NV_RS_HWMON_VALID_POWER;
}

static void reset_slot(void)
{
    memset(&mock_dev, 0, sizeof(mock_dev));
    mock_jiffies = 1000;
    mock_poll_rc = 0;
    mock_poll_calls = 0;
    mock_poll_publishes = 0;
    mock_poll_publishes_limits = 0;
    mock_poll_publishes_power = 0;
    mock_fail_with_data = 0;
    mock_on_unregister = NULL;
    mock_on_poll = NULL;
    mock_rmapi_lock_calls = 0;
    mock_rmapi_lock_depth = 0;
    mock_set_hwmon_poll_ms(500);
    sample_temp(40000);
}

static int failures;

#define CHECK(cond, what)                                                     \
    do {                                                                      \
        if (cond) {                                                           \
            printf("PASS %s\n", what);                                        \
        } else {                                                              \
            printf("FAIL %s\n", what);                                        \
            failures++;                                                       \
        }                                                                     \
    } while (0)

static void test_successful_equal_temperatures(void)
{
    reset_slot();
    CHECK(nv_rs_hwmon_register_dev(&mock_dev, 1) == 0, "register");
    mock_jiffies += 1000;
    CHECK(read_temp() == 40000, "first successful acquisition");
    mock_jiffies += 1000;
    CHECK(read_temp() == 40000, "equal consecutive temperature stays valid");
    nv_rs_hwmon_unregister_dev(&mock_dev);
}

static void test_first_read_error_and_recovery(void)
{
    reset_slot();
    mock_poll_rc = -5;
    CHECK(nv_rs_hwmon_register_dev(&mock_dev, 2) == 0, "register");
    mock_jiffies += 1000;
    CHECK(read_temp() == -ENODATA, "first failed poll reports -ENODATA immediately");
    mock_poll_rc = 0;
    mock_jiffies += 1000;
    CHECK(read_temp() == 40000, "recovery after a failed poll");
    nv_rs_hwmon_unregister_dev(&mock_dev);
}

static void test_repeated_read_errors(void)
{
    reset_slot();
    mock_poll_rc = -5;
    CHECK(nv_rs_hwmon_register_dev(&mock_dev, 3) == 0, "register");
    mock_jiffies += 1000;
    CHECK(read_temp() == -ENODATA, "first error");
    mock_jiffies += 1000;
    CHECK(read_temp() == -ENODATA, "repeated error");
    mock_jiffies += 1000;
    CHECK(read_power() == -ENODATA, "other live channels invalidated too");
    nv_rs_hwmon_unregister_dev(&mock_dev);
}

static void test_partial_sample_without_temperature(void)
{
    reset_slot();
    CHECK(nv_rs_hwmon_register_dev(&mock_dev, 4) == 0, "register");
    mock_jiffies += 1000;
    CHECK(read_temp() == 40000, "baseline temperature");
    mock_jiffies += 1000;
    sample_power_only();
    CHECK(read_power() == 28000000, "power from partial sample");
    CHECK(read_temp() == -ENODATA, "missing temperature invalidates the channel");
    mock_jiffies += 1000;
    sample_temp(41000);
    CHECK(read_temp() == 41000, "temperature recovers");
    nv_rs_hwmon_unregister_dev(&mock_dev);
}

static void test_passive_mirror_expiry(void)
{
    struct nv_rs_hwmon_sample m;

    reset_slot();
    mock_set_hwmon_poll_ms(0);
    CHECK(nv_rs_hwmon_register_dev(&mock_dev, 5) == 0, "register");
    memset(&m, 0, sizeof(m));
    m.temp_mc = 40000;
    m.valid_mask = NV_RS_HWMON_VALID_TEMP;
    nv_rs_hwmon_update_sample(5, &m);
    mock_jiffies += 1000;
    CHECK(read_temp() == 40000, "mirror reading within the maximum age");
    mock_jiffies += 6000;
    CHECK(read_temp() == -ENODATA, "mirror reading expires past the maximum age");
    nv_rs_hwmon_unregister_dev(&mock_dev);
    mock_set_hwmon_poll_ms(500);
}

static void test_cold_retry_throttling(void)
{
    reset_slot();
    mock_poll_rc = -5;
    CHECK(nv_rs_hwmon_register_dev(&mock_dev, 6) == 0, "register");
    mock_jiffies += 1000;
    CHECK(read_temp() == -ENODATA, "cold first failure");
    CHECK(mock_poll_calls == 1, "one attempt so far");
    CHECK(read_temp() == -ENODATA, "immediate retry is throttled");
    CHECK(mock_poll_calls == 1, "no new attempt inside the rate-limit window");
    mock_jiffies += 1000;
    CHECK(read_temp() == -ENODATA, "retry after the window");
    CHECK(mock_poll_calls == 2, "attempt count advanced exactly once");
    nv_rs_hwmon_unregister_dev(&mock_dev);
}

static void test_concurrent_mirror_beats_failed_poll(void)
{
    reset_slot();
    CHECK(nv_rs_hwmon_register_dev(&mock_dev, 7) == 0, "register");
    mock_jiffies += 1000;
    CHECK(read_temp() == 40000, "baseline");
    mock_jiffies += 1000;
    mock_poll_publishes = 1;
    mock_poll_rc = -5;
    CHECK(read_temp() == 42000, "fresher mirror sample survives the failed poll");
    mock_poll_publishes = 0;
    nv_rs_hwmon_unregister_dev(&mock_dev);
}

static void test_static_limits_survive_failures(void)
{
    reset_slot();
    CHECK(nv_rs_hwmon_register_dev(&mock_dev, 8) == 0, "register");
    nv_rs_hwmon_set_limits(8, 250000, 90, 100);
    mock_jiffies += 1000;
    CHECK(read_temp() == 40000, "baseline temperature");
    mock_poll_rc = -5;
    mock_jiffies += 1000;
    CHECK(read_temp() == -ENODATA, "live temperature invalidated");
    CHECK(read_temp_max() == 90000, "static temp_max preserved");
    CHECK(read_temp_crit() == 100000, "static temp_crit preserved");
    CHECK(read_power_cap() == 250000000, "static power_cap preserved");
    nv_rs_hwmon_unregister_dev(&mock_dev);
}

static void test_limits_only_mirror_does_not_suppress_invalidation(void)
{
    reset_slot();
    CHECK(nv_rs_hwmon_register_dev(&mock_dev, 9) == 0, "register");
    mock_jiffies += 1000;
    CHECK(read_temp() == 40000, "baseline");
    mock_jiffies += 1000;
    mock_poll_publishes_limits = 1;
    mock_poll_rc = -5;
    CHECK(read_temp() == -ENODATA, "limits-only publication cannot suppress invalidation");
    CHECK(read_power_cap() == 250000000, "the limits publication itself landed");
    mock_poll_publishes_limits = 0;
    nv_rs_hwmon_unregister_dev(&mock_dev);
}

static void test_temp1_label_selection(void)
{
    struct pci_dev mock_pci;
    const char *label = NULL;
    int rc;

    memset(&mock_pci, 0, sizeof(mock_pci));
    CHECK(strcmp(nv_rs_hwmon_label_for(PCI_VENDOR_ID_NVIDIA, 0x15f8),
                 "PH400 live TSENSE") == 0,
          "PH400 (Tesla P100 PCIe 16GB) gets its live-TSENSE label");
    CHECK(strcmp(nv_rs_hwmon_label_for(PCI_VENDOR_ID_NVIDIA, 0x25b2),
                 "nvdriver live TSENSE") == 0,
          "other NVIDIA boards get the generic label");
    CHECK(strcmp(nv_rs_hwmon_label_for(0x1234, 0x15f8),
                 "nvdriver live TSENSE") == 0,
          "a non-NVIDIA vendor never gets the PH400 label");
    CHECK(nv_rs_hwmon_label(&mock_dev) != NULL &&
          strcmp(nv_rs_hwmon_label(&mock_dev), "nvdriver live TSENSE") == 0,
          "a non-PCI device gets the generic label");
    mock_pci.vendor = PCI_VENDOR_ID_NVIDIA;
    mock_pci.device = 0x15f8;
    mock_pci.dev.is_pci = 1;
    mock_pci.dev.pci = &mock_pci;
    CHECK(strcmp(nv_rs_hwmon_label(&mock_pci.dev), "PH400 live TSENSE") == 0,
          "a PCI PH400 device resolves the PH400 label");
    mock_pci.device = 0x25b2;
    CHECK(strcmp(nv_rs_hwmon_label(&mock_pci.dev), "nvdriver live TSENSE") == 0,
          "a PCI non-PH400 device resolves the generic label");
    reset_slot();
    CHECK(nv_rs_hwmon_register_dev(&mock_dev, 30) == 0, "register");
    rc = nv_rs_hwmon_read_string(&mock_dev, hwmon_temp, hwmon_temp_label, 0, &label);
    CHECK(rc == 0 && label && strcmp(label, "nvdriver live TSENSE") == 0,
          "read_string serves the registered slot label");
    rc = nv_rs_hwmon_read_string(&mock_dev, hwmon_temp, hwmon_temp_input, 0, &label);
    CHECK(rc == -EOPNOTSUPP, "read_string refuses non-label attributes");
    rc = nv_rs_hwmon_read_string(&mock_dev, hwmon_power, hwmon_power_cap, 0, &label);
    CHECK(rc == -EOPNOTSUPP, "read_string refuses non-temperature types");
    nv_rs_hwmon_unregister_dev(&mock_dev);
}

static void test_temperature_age_is_independent_of_other_telemetry(void)
{
    struct nv_rs_hwmon_sample m;

    reset_slot();
    mock_set_hwmon_poll_ms(0);
    CHECK(nv_rs_hwmon_register_dev(&mock_dev, 10) == 0, "register");
    memset(&m, 0, sizeof(m));
    m.temp_mc = 40000;
    m.valid_mask = NV_RS_HWMON_VALID_TEMP;
    nv_rs_hwmon_update_sample(10, &m);
    mock_jiffies += 1000;
    memset(&m, 0, sizeof(m));
    m.power_cap_uw = 250000000u;
    m.valid_mask = NV_RS_HWMON_VALID_POWER_CAP;
    nv_rs_hwmon_update_sample(10, &m);
    CHECK(read_temp() == 40000, "limits-only publication leaves temperature readable");
    mock_jiffies += 1600;
    CHECK(read_temp() == -ENODATA, "temperature expired by its own age, bit still set");
    CHECK(read_power_cap() == 250000000, "limits publication unaffected");
    nv_rs_hwmon_unregister_dev(&mock_dev);
    mock_set_hwmon_poll_ms(500);
}

static void test_unsupported_polling_keeps_bounded_mirror_and_recovers(void)
{
    struct nv_rs_hwmon_sample m;

    reset_slot();
    CHECK(nv_rs_hwmon_register_dev(&mock_dev, 11) == 0, "register");
    memset(&m, 0, sizeof(m));
    m.temp_mc = 40000;
    m.valid_mask = NV_RS_HWMON_VALID_TEMP;
    nv_rs_hwmon_update_sample(11, &m);
    mock_poll_rc = -ENODEV;
    mock_jiffies += 1000;
    CHECK(read_temp() == 40000, "recent mirror sample retained on ENODEV");
    CHECK(mock_poll_calls == 1, "one unsupported attempt");
    mock_jiffies += 500;
    CHECK(read_temp() == 40000, "mirror sample retained within its age bound");
    CHECK(mock_poll_calls == 2, "unsupported provider is retried, not latched");
    mock_jiffies += 1000;
    CHECK(read_temp() == -ENODATA, "mirror expiry still applies without fresh publications");
    mock_poll_rc = 0;
    mock_jiffies += 1000;
    CHECK(read_temp() == 40000, "recovery once the provider appears");
    CHECK(mock_poll_calls == 4, "active poll resumed");
    nv_rs_hwmon_unregister_dev(&mock_dev);
}

static void test_mark_polled_never_claims_temperature_freshness(void)
{
    struct nv_rs_hwmon_sample m;

    reset_slot();
    mock_set_hwmon_poll_ms(0);
    CHECK(nv_rs_hwmon_register_dev(&mock_dev, 12) == 0, "register");
    memset(&m, 0, sizeof(m));
    m.temp_mc = 40000;
    m.valid_mask = NV_RS_HWMON_VALID_TEMP;
    nv_rs_hwmon_update_sample(12, &m);
    mock_jiffies += 300;
    nv_rs_hwmon_mark_polled(12);
    mock_jiffies += 2000;
    CHECK(read_temp() == -ENODATA, "mark_polled does not refresh temperature age");
    nv_rs_hwmon_unregister_dev(&mock_dev);
    mock_set_hwmon_poll_ms(500);
}

static void test_failed_poll_ignores_untrusted_sample_bits(void)
{
    reset_slot();
    CHECK(nv_rs_hwmon_register_dev(&mock_dev, 13) == 0, "register");
    mock_jiffies += 1000;
    CHECK(read_temp() == 40000, "baseline");
    mock_jiffies += 1000;
    mock_poll_rc = -5;
    mock_fail_with_data = 1;
    CHECK(read_temp() == -ENODATA, "untrusted bits on failure cannot keep temperature alive");
    nv_rs_hwmon_unregister_dev(&mock_dev);
}

static void test_mirror_is_incremental(void)
{
    struct nv_rs_hwmon_sample m;

    reset_slot();
    mock_set_hwmon_poll_ms(0);
    CHECK(nv_rs_hwmon_register_dev(&mock_dev, 14) == 0, "register");
    memset(&m, 0, sizeof(m));
    m.temp_mc = 40000;
    m.valid_mask = NV_RS_HWMON_VALID_TEMP;
    nv_rs_hwmon_update_sample(14, &m);
    mock_jiffies += 500;
    memset(&m, 0, sizeof(m));
    m.power_uw = 28000000u;
    m.valid_mask = NV_RS_HWMON_VALID_POWER;
    nv_rs_hwmon_update_sample(14, &m);
    CHECK(read_temp() == 40000, "unrelated mirror update keeps temperature valid");
    CHECK(read_power() == 28000000, "the incremental power update landed");
    nv_rs_hwmon_unregister_dev(&mock_dev);
    mock_set_hwmon_poll_ms(500);
}

static void test_non_temp_mirror_does_not_block_poll_temperature(void)
{
    reset_slot();
    CHECK(nv_rs_hwmon_register_dev(&mock_dev, 15) == 0, "register");
    mock_jiffies += 1000;
    CHECK(read_temp() == 40000, "baseline");
    mock_jiffies += 1000;
    mock_poll_publishes_power = 1;
    CHECK(read_temp() == 40000, "power-only mirror cannot suppress the polled temperature");
    mock_poll_publishes_power = 0;
    nv_rs_hwmon_unregister_dev(&mock_dev);
}

static void test_poll_stale_temp_does_not_overwrite_newer_mirror_temp(void)
{
    reset_slot();
    CHECK(nv_rs_hwmon_register_dev(&mock_dev, 16) == 0, "register");
    mock_jiffies += 1000;
    CHECK(read_temp() == 40000, "baseline");
    mock_jiffies += 1000;
    mock_poll_publishes = 1;   /* same-jiffy mirror temp 42000 during the poll */
    sample_temp(41000);        /* the poll result itself carries 41000 */
    CHECK(read_temp() == 42000, "same-jiffy mirror temperature wins over the poll result");
    mock_poll_publishes = 0;
    nv_rs_hwmon_unregister_dev(&mock_dev);
}

static void test_static_limits_arrive_via_successful_polls(void)
{
    reset_slot();
    memset(&mock_sample, 0, sizeof(mock_sample));
    mock_sample.temp_mc = 40000;
    mock_sample.temp_max_mc = 90000;
    mock_sample.temp_crit_mc = 100000;
    mock_sample.power_cap_uw = 250000000u;
    mock_sample.valid_mask = NV_RS_HWMON_VALID_TEMP |
                             NV_RS_HWMON_VALID_TEMP_MAX |
                             NV_RS_HWMON_VALID_TEMP_CRIT |
                             NV_RS_HWMON_VALID_POWER_CAP;
    CHECK(nv_rs_hwmon_register_dev(&mock_dev, 17) == 0, "register");
    mock_jiffies += 1000;
    CHECK(read_temp() == 40000, "live temperature from the poll");
    CHECK(read_temp_max() == 90000, "temp_max published by the poll provider");
    CHECK(read_temp_crit() == 100000, "temp_crit published by the poll provider");
    CHECK(read_power_cap() == 250000000, "power_cap published by the poll provider");
    mock_poll_rc = -5;
    mock_jiffies += 1000;
    CHECK(read_temp() == -ENODATA, "failed poll invalidates live data");
    CHECK(read_temp_max() == 90000, "static limits survive the failed poll");
    CHECK(read_power_cap() == 250000000, "power_cap survives the failed poll");
    nv_rs_hwmon_unregister_dev(&mock_dev);
}

static void test_long_poll_interval_honors_request_and_exposes_expiry(void)
{
    reset_slot();
    mock_set_hwmon_poll_ms(60000);
    CHECK(nv_rs_hwmon_register_dev(&mock_dev, 18) == 0, "register");
    mock_jiffies += 61000;
    CHECK(read_temp() == 40000, "baseline acquisition after the cold-start window");
    CHECK(mock_poll_calls == 1, "one poll");
    mock_jiffies += 3000;
    CHECK(read_temp() == -ENODATA, "expired cache reports -ENODATA inside a long window");
    CHECK(mock_poll_calls == 1, "requested minimum interval is honored, not clamped");
    mock_jiffies += 58000;
    CHECK(read_temp() == 40000, "next eligible poll refreshes");
    CHECK(mock_poll_calls == 2, "poll advanced after the configured window");
    nv_rs_hwmon_unregister_dev(&mock_dev);
    mock_set_hwmon_poll_ms(500);
}

static void test_intermediate_poll_interval_returns_enodata_then_recovers(void)
{
    reset_slot();
    mock_set_hwmon_poll_ms(1000);
    CHECK(nv_rs_hwmon_register_dev(&mock_dev, 19) == 0, "register");
    mock_jiffies += 1000;
    CHECK(read_temp() == 40000, "acquisition");
    mock_jiffies += 500;
    CHECK(read_temp() == 40000, "fresh inside the interval and the age bound");
    CHECK(mock_poll_calls == 1, "no poll inside the requested window");
    mock_jiffies += 2000;
    CHECK(read_temp() == 40000, "expiry triggers a poll at the next eligible read");
    CHECK(mock_poll_calls == 2, "poll advanced exactly once");
    nv_rs_hwmon_unregister_dev(&mock_dev);
    mock_set_hwmon_poll_ms(500);
}

static void test_default_interval_never_starves_a_healthy_provider(void)
{
    reset_slot();
    CHECK(nv_rs_hwmon_register_dev(&mock_dev, 19) == 0, "register");
    mock_jiffies += 1000;
    CHECK(read_temp() == 40000, "first acquisition");
    CHECK(mock_poll_calls == 1, "one poll so far");
    mock_jiffies += 400;
    CHECK(read_temp() == 40000, "reading inside the poll window stays valid");
    CHECK(mock_poll_calls == 1, "no poll inside the rate-limit window");
    mock_jiffies += 200;
    CHECK(read_temp() == 40000, "next window re-polls and stays fresh");
    CHECK(mock_poll_calls == 2, "poll advanced exactly once");
    nv_rs_hwmon_unregister_dev(&mock_dev);
}

static void test_cold_start_acquires_immediately(void)
{
    reset_slot();
    mock_jiffies = 100; /* before the poll interval elapses since boot */
    CHECK(nv_rs_hwmon_register_dev(&mock_dev, 20) == 0, "register");
    CHECK(read_temp() == 40000, "first read acquires immediately, no sentinel throttle");
    CHECK(mock_poll_calls == 1, "exactly one poll");
    CHECK(read_temp() == 40000, "fresh reading served");
    CHECK(mock_poll_calls == 1, "no second poll inside the window");
    nv_rs_hwmon_unregister_dev(&mock_dev);
}

static void test_stale_and_dormant_channels_never_serve_beyond_the_bound(void)
{
    struct nv_rs_hwmon_sample m;

    reset_slot();
    mock_set_hwmon_poll_ms(0);
    CHECK(nv_rs_hwmon_register_dev(&mock_dev, 20) == 0, "register");
    memset(&m, 0, sizeof(m));
    m.temp_mc = 40000;
    m.valid_mask = NV_RS_HWMON_VALID_TEMP;
    nv_rs_hwmon_update_sample(20, &m);
    mock_jiffies += 100;
    CHECK(read_temp() == 40000, "fresh reading");
    mock_jiffies += 4000;
    CHECK(read_temp() == -ENODATA, "observed expiry invalidates the channel");
    mock_jiffies += 9223372036854775808UL; /* a huge dormant offset */
    CHECK(read_temp() == -ENODATA, "cleared channel cannot revive after a dormant period");
    nv_rs_hwmon_update_sample(20, &m);
    CHECK(read_temp() == 40000, "a new publication restores the channel");
    nv_rs_hwmon_unregister_dev(&mock_dev);
    mock_set_hwmon_poll_ms(500);
}

static long drain_read_rc;
static u32 drain_seen_gpu_id;

static void drain_probe_callback(void)
{
    const struct nv_rs_hwmon_slot *slot = dev_get_drvdata(&mock_dev);
    struct nv_rs_hwmon_sample m;

    drain_seen_gpu_id = slot ? READ_ONCE(slot->gpu_id) : 0;
    /* Concurrent sysfs read during hwmon_device_unregister() must skip polling. */
    drain_read_rc = read_temp();
    /* Concurrent mirror publication must also ignore removing slots. */
    memset(&m, 0, sizeof(m));
    m.temp_mc = 45000;
    m.valid_mask = NV_RS_HWMON_VALID_TEMP;
    nv_rs_hwmon_update_sample(21, &m);
}

static void test_unregister_drain_skips_poll_and_keeps_gpu_id(void)
{
    const struct nv_rs_hwmon_slot *slot;

    reset_slot();
    CHECK(nv_rs_hwmon_register_dev(&mock_dev, 21) == 0, "register drain slot");
    slot = dev_get_drvdata(&mock_dev);
    drain_read_rc = 0;
    drain_seen_gpu_id = 0;
    mock_on_unregister = drain_probe_callback;
    nv_rs_hwmon_unregister_dev(&mock_dev);
    mock_on_unregister = NULL;

    CHECK(drain_seen_gpu_id == 21, "gpu_id stays non-zero until hwmon_device_unregister finishes");
    CHECK(mock_poll_calls == 0, "in-flight read during unregister does not poll");
    CHECK(drain_read_rc == -ENODATA, "removing slot read returns -ENODATA without stale data");
    CHECK(slot->gpu_id == 0 && !slot->in_use, "slot released cleanly after unregister drain");
}

/* A publisher can pass in_use / !removing / gpu_id and take sample_lock
 * before unregister runs. Unregister then clears gpu_id and in_use under
 * the global mutex only, and the next register must not spin_lock_init
 * the lock that publisher still holds. */
static void test_reregister_does_not_reinit_held_sample_lock(void)
{
    struct device dev_a;
    struct device dev_b;
    struct nv_rs_hwmon_slot *slot;
    int rc;

    reset_slot();
    memset(&dev_a, 0, sizeof(dev_a));
    memset(&dev_b, 0, sizeof(dev_b));
    CHECK(nv_rs_hwmon_register_dev(&dev_a, 40) == 0, "register");
    slot = dev_get_drvdata(&dev_a);
    CHECK(slot != NULL, "registered slot");
    if (!slot)
        return;
    slot->sample_lock.locked = 1;
    nv_rs_hwmon_unregister_dev(&dev_a);
    CHECK(slot->sample_lock.locked == 1,
          "unregister leaves a held sample_lock held");
    rc = nv_rs_hwmon_register_dev(&dev_b, 41);
    CHECK(rc == 0, "re-register");
    CHECK(dev_get_drvdata(&dev_b) == slot, "re-registration reuses the released slot");
    CHECK(slot->sample_lock.locked == 1,
          "re-registration does not reinitialize a held sample_lock");
    slot->sample_lock.locked = 0;
    if (rc == 0)
        nv_rs_hwmon_unregister_dev(&dev_b);
}

static void mark_removing_during_poll(void)
{
    struct nv_rs_hwmon_slot *slot = dev_get_drvdata(&mock_dev);

    if (slot)
        WRITE_ONCE(slot->removing, true);
}

static void test_removal_during_failing_poll_returns_enodata(void)
{
    struct nv_rs_hwmon_slot *slot;

    reset_slot();
    CHECK(nv_rs_hwmon_register_dev(&mock_dev, 22) == 0, "register mid-poll slot");
    slot = dev_get_drvdata(&mock_dev);
    mock_jiffies += 1000;
    CHECK(read_temp() == 40000, "initial cached reading valid");

    mock_jiffies += 600;
    mock_poll_rc = -5;
    mock_on_poll = mark_removing_during_poll;
    CHECK(read_temp() == -ENODATA, "failing poll during removal returns -ENODATA");
    mock_on_poll = NULL;
    CHECK((atomic_read(&slot->valid_mask) & NV_RS_HWMON_VALID_TEMP) == 0,
          "failing poll during removal invalidates valid_mask");
    WRITE_ONCE(slot->removing, false);
    nv_rs_hwmon_unregister_dev(&mock_dev);
}

struct mock_custom_ctx {
    u32 expected_magic;
    int rc;
    int calls;
    u32 gpc_mhz;
    int publish_mirror_gpc;
    int mark_removing;
    struct nv_rs_hwmon_slot *slot;
};

static int mock_custom_poll_fn(void *cookie, struct nv_rs_hwmon_sample *out)
{
    struct mock_custom_ctx *ctx = (struct mock_custom_ctx *)cookie;

    assert(ctx && ctx->expected_magic == 0x564f4c54U);
    assert(mock_rmapi_lock_depth == 0);
    ctx->calls++;
    if (ctx->mark_removing && ctx->slot)
        WRITE_ONCE(ctx->slot->removing, true);
    if (ctx->publish_mirror_gpc) {
        struct nv_rs_hwmon_sample m;
        memset(&m, 0, sizeof(m));
        m.gpc_mhz = 905;
        m.valid_mask = NV_RS_HWMON_VALID_GPC_CLK;
        nv_rs_hwmon_update_sample(23, &m);
    }
    if (ctx->rc != 0)
        return ctx->rc;
    memset(out, 0, sizeof(*out));
    out->gpc_mhz = ctx->gpc_mhz;
    out->temp_max_mc = 95000;
    out->temp_crit_mc = 105000;
    out->power_cap_uw = 15000000ULL;
    out->valid_mask = NV_RS_HWMON_VALID_GPC_CLK |
                      NV_RS_HWMON_VALID_TEMP_MAX |
                      NV_RS_HWMON_VALID_TEMP_CRIT |
                      NV_RS_HWMON_VALID_POWER_CAP;
    return 0;
}

static long read_gpc_clock_mhz(void)
{
    char buf[64];
    ssize_t rc = gpc_clock_mhz_show(&mock_dev, &dev_attr_gpc_clock_mhz, buf);
    long v = 0;
    int i = 0;

    if (rc < 0)
        return (long)rc;
    while (buf[i] >= '0' && buf[i] <= '9') {
        v = v * 10 + (buf[i] - '0');
        i++;
    }
    return v;
}

static void test_custom_poll_callback_live_gpc_clock(void)
{
    struct mock_custom_ctx ctx;
    struct nv_rs_hwmon_slot *slot;
    struct nv_rs_hwmon_sample m;

    reset_slot();
    memset(&ctx, 0, sizeof(ctx));
    ctx.expected_magic = 0x564f4c54U;
    ctx.rc = 0;
    ctx.gpc_mhz = 675;

    CHECK(nv_rs_hwmon_register_dev_poll(&mock_dev, 23, mock_custom_poll_fn, &ctx) == 0,
          "register_dev_poll with custom callback");
    slot = dev_get_drvdata(&mock_dev);
    ctx.slot = slot;
    CHECK(slot && slot->poll_fn == mock_custom_poll_fn && slot->poll_cookie == &ctx,
          "slot stores poll_fn and poll_cookie before sysfs reads");

    mock_jiffies += 1000;
    CHECK(read_gpc_clock_mhz() == 675, "custom poll_fn serves live gpc_clock_mhz");
    CHECK(mock_rmapi_lock_calls == 0 && mock_poll_calls == 0,
          "custom poll_fn bypasses rmapi_node_lock and ga10x poll");
    CHECK(read_temp_max() == 95000, "custom poll_fn populates temp_max");
    CHECK(read_temp_crit() == 105000, "custom poll_fn populates temp_crit");
    CHECK(read_power_cap() == 15000000, "custom poll_fn populates power_cap");
    CHECK(read_temp() == -ENODATA, "unpopulated live temp channel stays -ENODATA");
    CHECK(ctx.calls == 1, "one custom poll inside rate-limit window");

    /* Rate-limit skips second poll within 500 ms, then updates on next window. */
    mock_jiffies += 200;
    ctx.gpc_mhz = 1377;
    CHECK(read_gpc_clock_mhz() == 675 && ctx.calls == 1, "cached inside rate-limit window");
    mock_jiffies += 400;
    CHECK(read_gpc_clock_mhz() == 1377 && ctx.calls == 2, "refreshes after rate-limit window");

    /* -ENODATA invalidates gpc_clock_mhz while preserving static limits. */
    mock_jiffies += 600;
    ctx.rc = -ENODATA;
    CHECK(read_gpc_clock_mhz() == -ENODATA, "-ENODATA invalidates live gpc_clock_mhz");
    CHECK(read_temp_max() == 95000 && read_power_cap() == 15000000,
          "static limits preserved across -ENODATA");

    /* -ENODEV preserves recent mirror publication within its age bound. */
    memset(&m, 0, sizeof(m));
    m.gpc_mhz = 828;
    m.valid_mask = NV_RS_HWMON_VALID_GPC_CLK;
    nv_rs_hwmon_update_sample(23, &m);
    mock_jiffies += 600;
    ctx.rc = -ENODEV;
    CHECK(read_gpc_clock_mhz() == 828, "-ENODEV retains recent mirror sample");

    /* Concurrent same-jiffy mirror publication beats failing custom poll. */
    mock_jiffies += 600;
    ctx.rc = -5;
    ctx.publish_mirror_gpc = 1;
    CHECK(read_gpc_clock_mhz() == 905, "same-jiffy mirror beats failing custom poll");
    ctx.publish_mirror_gpc = 0;

    /* Removal during failing custom poll invalidates live mask and returns -ENODATA. */
    mock_jiffies += 600;
    ctx.rc = -5;
    ctx.mark_removing = 1;
    CHECK(read_gpc_clock_mhz() == -ENODATA, "removal during failing custom poll returns -ENODATA");
    CHECK((atomic_read(&slot->valid_mask) & NV_RS_HWMON_VALID_GPC_CLK) == 0,
          "removal during failing custom poll invalidates valid_mask");
    ctx.mark_removing = 0;
    WRITE_ONCE(slot->removing, false);

    nv_rs_hwmon_unregister_dev(&mock_dev);
    CHECK(slot->poll_fn == NULL && slot->poll_cookie == NULL && !slot->in_use,
          "unregister drains poll_lock and clears poll_fn/poll_cookie before freeing slot");
}

static void test_fan_curve_summary(void)
{
    long v = 0;

    (void)v;
    reset_slot();
    mock_poll_rc = -ENODEV;
    CHECK(nv_rs_hwmon_register_dev(&mock_dev, 23) == 0, "register fan curve slot");
    /* Fan curve sysfs exposure: -ENODATA before publish, formatted after, -ENODATA after clear. */
    {
        char buf[512];
        struct nv_rs_fan_curve_info info;
        ssize_t n;

        CHECK(fan_curve_show(&mock_dev, &dev_attr_fan_curve, buf) == -ENODATA,
              "fan_curve returns -ENODATA before publication");
        memset(&info, 0, sizeof(info));
        info.is_custom = 1;
        info.pwm_min_pct = 30;
        info.pwm_max_pct = 100;
        info.pwm_mid_pct = 66;
        info.rpm_min = 1110;
        info.rpm_max = 3700;
        info.rpm_mid = 2442;
        info.tj_mid_c10 = 730;
        info.pwm_slope0_c100 = 158;
        info.pwm_slope1_c100 = 378;
        info.sample_temps[0] = 50;
        info.sample_pwms[0] = 30;
        info.sample_temps[1] = 82;
        info.sample_pwms[1] = 100;
        info.sample_count = 2;
        nv_rs_hwmon_set_fan_curve(23, &info);
        n = fan_curve_show(&mock_dev, &dev_attr_fan_curve, buf);
        CHECK(n > 0 && strstr(buf, "mode=custom") != NULL
                  && strstr(buf, "pivot=73.0C:66%(2442rpm)") != NULL
                  && strstr(buf, "points=50:30,82:100") != NULL,
              "fan_curve formats published custom curve summary");
        nv_rs_hwmon_set_fan_curve(23, NULL);
        CHECK(fan_curve_show(&mock_dev, &dev_attr_fan_curve, buf) == -ENODATA,
              "fan_curve returns -ENODATA after clear");
    }
    nv_rs_hwmon_unregister_dev(&mock_dev);
}

static long read_pwm(void)
{
    long v = 0;
    int rc = nv_rs_hwmon_read(&mock_dev, hwmon_pwm, hwmon_pwm_input, 0, &v);

    return rc ? rc : v;
}

static void test_pwm_expires_and_refreshes(void)
{
    reset_slot();
    CHECK(nv_rs_hwmon_register_dev(&mock_dev, 24) == 0, "register pwm slot");
    mock_poll_calls = 0;
    CHECK(read_pwm() == -ENODATA, "pwm1 returns -ENODATA before publication");
    CHECK(mock_poll_calls == 1, "a pwm1 read asks for the on-demand refresh");
    nv_rs_hwmon_update_pwm(24, 128);
    CHECK(read_pwm() == 128, "pwm1 serves a fresh duty");
    nv_rs_hwmon_update_pwm(24, 0);
    mock_jiffies += 1000;
    CHECK(read_pwm() == 0, "a fresh duty of 0 is a valid reading");
    /* The publisher stops (runtime stopped or device suspended). */
    mock_jiffies += 6000;
    CHECK(read_pwm() == -ENODATA, "pwm1 expires past the maximum age");
    mock_jiffies -= 6000;
    CHECK(read_pwm() == -ENODATA, "an expired duty stays invalid until republished");
    nv_rs_hwmon_update_pwm(24, 255);
    CHECK(read_pwm() == 255, "pwm1 recovers on the next publication");
    nv_rs_hwmon_update_pwm(24, -1);
    CHECK(read_pwm() == -ENODATA, "an unreadable duty is published as -ENODATA");
    nv_rs_hwmon_unregister_dev(&mock_dev);
}

/* The Boost 3.0 publisher is the only writer of these channels between
 * mirror passes: what it publishes must be servable on its own. */
static void test_gp10x_telemetry_publication_is_fresh_by_itself(void)
{
    struct nv_rs_hwmon_slot *slot;
    u64 power_seq;

    reset_slot();
    mock_set_hwmon_poll_ms(0);
    CHECK(nv_rs_hwmon_register_dev(&mock_dev, 27) == 0, "register gp10x telemetry slot");
    slot = dev_get_drvdata(&mock_dev);
    /* No mirror pass for longer than the maximum age (node mutex busy). */
    mock_jiffies += 60000;
    nv_rs_hwmon_update_gp10x_telemetry(27, 61000, 843750, U32_MAX);
    CHECK(read_power() == 61000000, "a direct power publication is served without a mirror pass");
    mock_jiffies += 6000;
    CHECK(read_power() == -ENODATA, "a direct power publication expires past the maximum age");
    nv_rs_hwmon_update_gp10x_telemetry(27, 62000, 843750, U32_MAX);
    CHECK(read_power() == 62000000, "the next direct publication is fresh again");
    power_seq = slot->pub_seq[NV_RS_HWMON_LIVE_POWER];
    nv_rs_hwmon_update_gp10x_telemetry(27, 0, 0, 0);
    CHECK(read_power() == -ENODATA, "a zero publication invalidates the reading");
    CHECK(slot->pub_seq[NV_RS_HWMON_LIVE_POWER] == power_seq + 1,
          "an invalidation counts as a publication");

    mock_before_spin_lock = mark_removing_during_poll;
    nv_rs_hwmon_update_gp10x_telemetry(27, 63000, 843750, U32_MAX);
    WRITE_ONCE(slot->removing, false);
    CHECK(read_power() == -ENODATA, "a publication during removal stores nothing");
    nv_rs_hwmon_unregister_dev(&mock_dev);
    mock_set_hwmon_poll_ms(500);
}

/* Which valid bits a Boost 3.0 publication sets and clears, and that it
 * touches only the slot of its own GPU. */
static void test_gp10x_telemetry_validity_transitions(void)
{
    const u32 unrelated = NV_RS_HWMON_VALID_TEMP | NV_RS_HWMON_VALID_MEM_CLK |
                          NV_RS_HWMON_VALID_POWER_CAP;
    const u32 telemetry = NV_RS_HWMON_VALID_POWER | NV_RS_HWMON_VALID_VOLT |
                          NV_RS_HWMON_VALID_GPC_CLK;
    struct nv_rs_hwmon_slot *target;
    struct nv_rs_hwmon_slot *other = NULL;
    u64 seq;
    int i;

    reset_slot();
    CHECK(nv_rs_hwmon_register_dev(&mock_dev, 28) == 0, "register validity slot");
    target = dev_get_drvdata(&mock_dev);
    for (i = 0; i < NV_RS_HWMON_MAX_GPUS; i++)
        if (&nv_rs_hwmon_slots[i] != target)
            other = &nv_rs_hwmon_slots[i];
    /* A second published GPU, and its id must not be confused with 28. */
    spin_lock_init(&other->sample_lock);
    WRITE_ONCE(other->gpu_id, 29);
    WRITE_ONCE(other->removing, false);
    atomic_set(&other->valid_mask, (int)(unrelated | telemetry));
    other->mirror_seq = 0;
    WRITE_ONCE(other->in_use, true);
    atomic_set(&target->valid_mask, (int)unrelated);
    seq = target->mirror_seq;

    nv_rs_hwmon_update_gp10x_telemetry(28, 250000, 1062500, 1961);
    CHECK((u32)atomic_read(&target->valid_mask) == (unrelated | telemetry),
          "a full publication validates power, voltage and clock only");
    CHECK(atomic64_read(&target->power_uw) == 250000000 &&
          atomic_read(&target->volt_mv) == 1062 && atomic_read(&target->gpc_mhz) == 1961,
          "a full publication stores its values");
    nv_rs_hwmon_update_gp10x_telemetry(28, 0, 0, 0);
    CHECK((u32)atomic_read(&target->valid_mask) == unrelated,
          "a zero publication clears exactly its three channels");
    nv_rs_hwmon_update_gp10x_telemetry(28, 125000, 900000, 1582);
    CHECK((u32)atomic_read(&target->valid_mask) == (unrelated | telemetry),
          "recovery revalidates the channels");
    nv_rs_hwmon_update_gp10x_telemetry(28, 0, 0, U32_MAX);
    CHECK((u32)atomic_read(&target->valid_mask) == (unrelated | NV_RS_HWMON_VALID_GPC_CLK) &&
          atomic_read(&target->gpc_mhz) == 1582,
          "a publication without a clock leaves the clock channel alone");
    nv_rs_hwmon_update_gp10x_telemetry(99, 1, 1, 1);
    CHECK(target->mirror_seq == seq + 4, "each publication for the GPU counts once");
    CHECK(other->mirror_seq == 0 &&
          (u32)atomic_read(&other->valid_mask) == (unrelated | telemetry),
          "another GPU's slot is not touched");
    WRITE_ONCE(other->in_use, false);
    nv_rs_hwmon_unregister_dev(&mock_dev);
}

/* The slot is unregistered and registered again for GPU 26 while a
 * publisher for GPU 25 waits for its lock. */
static void reuse_slot_for_another_gpu(void)
{
    struct nv_rs_hwmon_slot *slot = dev_get_drvdata(&mock_dev);

    WRITE_ONCE(slot->gpu_id, 26);
}

static void test_fan_publishers_recheck_the_slot_under_the_lock(void)
{
    char buf[512];
    struct nv_rs_fan_curve_info info;
    struct nv_rs_hwmon_slot *slot;

    reset_slot();
    mock_set_hwmon_poll_ms(0);
    memset(&info, 0, sizeof(info));
    info.sample_count = 2;
    info.sample_temps[1] = 82;
    info.sample_pwms[1] = 100;
    CHECK(nv_rs_hwmon_register_dev(&mock_dev, 25) == 0, "register fan publisher slot");
    slot = dev_get_drvdata(&mock_dev);

    mock_before_spin_lock = reuse_slot_for_another_gpu;
    nv_rs_hwmon_update_pwm(25, 200);
    CHECK(read_pwm() == -ENODATA, "a pwm publication that lost its slot stores nothing");
    WRITE_ONCE(slot->gpu_id, 25);
    mock_before_spin_lock = reuse_slot_for_another_gpu;
    nv_rs_hwmon_set_fan_curve(25, &info);
    CHECK(fan_curve_show(&mock_dev, &dev_attr_fan_curve, buf) == -ENODATA,
          "a fan curve publication that lost its slot stores nothing");
    WRITE_ONCE(slot->gpu_id, 25);

    mock_before_spin_lock = mark_removing_during_poll;
    nv_rs_hwmon_update_pwm(25, 200);
    WRITE_ONCE(slot->removing, false);
    mock_before_spin_lock = mark_removing_during_poll;
    nv_rs_hwmon_set_fan_curve(25, &info);
    /* Removal already visible before the lock: update_pwm did not test it. */
    nv_rs_hwmon_update_pwm(25, 200);
    WRITE_ONCE(slot->removing, false);
    CHECK(read_pwm() == -ENODATA, "a pwm publication during removal stores nothing");
    CHECK(fan_curve_show(&mock_dev, &dev_attr_fan_curve, buf) == -ENODATA,
          "a fan curve publication during removal stores nothing");

    nv_rs_hwmon_update_pwm(25, 200);
    nv_rs_hwmon_set_fan_curve(25, &info);
    CHECK(read_pwm() == 200, "an undisturbed pwm publication is stored");
    CHECK(fan_curve_show(&mock_dev, &dev_attr_fan_curve, buf) > 0,
          "an undisturbed fan curve publication is stored");
    nv_rs_hwmon_unregister_dev(&mock_dev);
    mock_set_hwmon_poll_ms(500);
}

#else /* !IS_ENABLED(CONFIG_HWMON) */

static int failures;

#define CHECK(cond, what)                                                     \
    do {                                                                      \
        if (cond) {                                                           \
            printf("PASS %s\n", what);                                        \
        } else {                                                              \
            printf("FAIL %s\n", what);                                        \
            failures++;                                                       \
        }                                                                     \
    } while (0)

static void test_disabled_hwmon_stubs(void)
{
    struct nv_rs_hwmon_sample m;

    memset(&m, 0, sizeof(m));
    memset(&mock_hwmon, 0, sizeof(mock_hwmon));
    CHECK(nv_rs_hwmon_register_dev(&mock_dev, 77) == 0, "disabled register_dev succeeds as no-op");
    CHECK(nv_rs_hwmon_register_dev_poll(&mock_dev, 77, NULL, NULL) == 0,
          "disabled register_dev_poll succeeds as no-op");
    nv_rs_hwmon_update(77, 50, 10000, 900000, 1200, 1600, 50, 20);
    nv_rs_hwmon_update_sample(77, &m);
    nv_rs_hwmon_update_pwm(77, 128);
    nv_rs_hwmon_update_gp10x_telemetry(77, 61000, 843750, 1582);
    nv_rs_hwmon_mark_polled(77);
    nv_rs_hwmon_set_limits(77, 15000, 85, 95);
    nv_rs_hwmon_set_fan_curve(77, NULL);
    nv_rs_hwmon_unregister_dev(&mock_dev);
    CHECK(nv_rs_hwmon_register(NULL) == 0, "disabled pci register succeeds as no-op");
    nv_rs_hwmon_unregister(NULL);
}

#endif /* IS_ENABLED(CONFIG_HWMON) */

int main(void)
{
    failures = 0;
#if IS_ENABLED(CONFIG_HWMON)
    test_successful_equal_temperatures();
    test_first_read_error_and_recovery();
    test_repeated_read_errors();
    test_partial_sample_without_temperature();
    test_passive_mirror_expiry();
    test_cold_retry_throttling();
    test_concurrent_mirror_beats_failed_poll();
    test_static_limits_survive_failures();
    test_limits_only_mirror_does_not_suppress_invalidation();
    test_temperature_age_is_independent_of_other_telemetry();
    test_unsupported_polling_keeps_bounded_mirror_and_recovers();
    test_mark_polled_never_claims_temperature_freshness();
    test_failed_poll_ignores_untrusted_sample_bits();
    test_mirror_is_incremental();
    test_non_temp_mirror_does_not_block_poll_temperature();
    test_poll_stale_temp_does_not_overwrite_newer_mirror_temp();
    test_static_limits_arrive_via_successful_polls();
    test_long_poll_interval_honors_request_and_exposes_expiry();
    test_intermediate_poll_interval_returns_enodata_then_recovers();
    test_default_interval_never_starves_a_healthy_provider();
    test_cold_start_acquires_immediately();
    test_stale_and_dormant_channels_never_serve_beyond_the_bound();
    test_unregister_drain_skips_poll_and_keeps_gpu_id();
    test_reregister_does_not_reinit_held_sample_lock();
    test_removal_during_failing_poll_returns_enodata();
    test_custom_poll_callback_live_gpc_clock();
    test_temp1_label_selection();
    test_fan_curve_summary();
    test_pwm_expires_and_refreshes();
    test_fan_publishers_recheck_the_slot_under_the_lock();
    test_gp10x_telemetry_publication_is_fresh_by_itself();
    test_gp10x_telemetry_validity_transitions();
#else
    test_disabled_hwmon_stubs();
#endif
    printf("%s\n", failures ? "FAILED" : "ALL PASSED");
    return failures ? 1 : 0;
}
