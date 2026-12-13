//! GP107 PMU startup and shutdown on the authenticated firmware image.
//!
//! The caller owns the saved framebuffer range, the exclusive register lease,
//! and the ACR rollback. The transport lives until the caller closes it.

use crate::kernel_vec::KernelVec;
use core::{
    ffi::c_void,
    sync::atomic::{fence, Ordering},
};
use nv_rs_abi::NvStatus;
use nv_rs_core::gpu::gp107_boost;
use nv_rs_core::gpu::gp107_clock_transition::{
    FllClocks, LogicRail, OperatingPoint, VoltageAction, GPC2CLK, SYS2CLK, XBAR2CLK,
};
use nv_rs_core::gpu::gp107_pmu_init::Framebuffer;
use nv_rs_core::gpu::{
    gp107_clock_control, gp107_clock_domains, gp107_clock_fll, gp107_clock_points,
    gp107_clock_programs, gp107_clock_pstate, gp107_clock_thermal, gp107_clock_transition,
    gp107_clock_vfe, gp107_clock_vin, gp107_pmu_init, gp107_voltage, gp10x_boost3, gp10x_fan, gp10x_idle, gp10x_mclk_p0, gr_level, pmu_bar2,
    pmu_events, pmu_fbq, pmu_irq_service, pmu_level, pmu_ls_start, pmu_unload, pmu_volt,
};

use super::{
    instance_image, nv_rs_bringup_note, nv_rs_os_schedule_tick, reset_falcon, write_image,
    Aperture, ImageBuffer, PAGE, PMU, SEC2,
};
use crate::{clock::LinuxClock, gpu::LockedGpuRegisters};

const DEADLINE_NS: u64 = 2_000_000_000;
const INVALID_STATE: NvStatus = NvStatus(0x40);
const IO_ERROR: NvStatus = NvStatus(0xffff);
const BOOT_VECTOR: u32 = 0x5e00;
const OS_WORD: u32 = 0x0249_8436;
const BUILD_MAGIC_OFFSET: u64 = 0x1_0610;
const BUS_FLUSH: u32 = 0x7_0000;
const LTC_FLUSH: u32 = 0x7_0010;
// Controller IDs 3 and 4 (GPC), 2 (XBAR), and 0 (SYS).
const FLL_BASES: [u32; 4] = [0x1e0200, 0x1e0600, 0x136400, 0x136e00];
const FLL_READBACK: [(u32, u8); 4] = [(GPC2CLK, 3), (GPC2CLK, 4), (XBAR2CLK, 2), (SYS2CLK, 0)];
const FLL_LOCK_ENABLED: u32 = 0x0001_0001;
const LIVE_ROLLBACK_RETRIES: u8 = 2;

const FLL_CONTROLLERS: [(u32, u8, u32); 8] = [
    (GPC2CLK, 3, 0x1e0200), (GPC2CLK, 4, 0x1e0600),
    (GPC2CLK, 5, 0x1e0a00), (GPC2CLK, 6, 0x1e0e00),
    (GPC2CLK, 7, 0x1e1200), (GPC2CLK, 8, 0x1e1600),
    (XBAR2CLK, 2, 0x136400), (SYS2CLK, 0, 0x136e00),
];
const PROM_BASE: u32 = 0x30_0000;
const JOB_IDLE_LOG_RATED: u32 = 1;
const JOB_IDLE_LOG_LOW: u32 = 2;
const JOB_IDLE_LOG_BACK: u32 = 3;
const JOB_IDLE_LOG_BACK_FROM_LOW: u32 = 4;
const JOB_IDLE_LOG_FAILED: u32 = 5;
const JOB_IDLE_LOG_CHURN: u32 = 6;
const JOB_IDLE_LOG_NO_LOW_POINT: u32 = 7;
const JOB_IDLE_LOG_MEM_DOWN: u32 = 8;
const JOB_IDLE_LOG_MEM_UP: u32 = 9;
const JOB_IDLE_LOG_MEM_FAILED: u32 = 10;
const JOB_IDLE_LOG_MEM_UP_SWITCHED_OFF: u32 = 11;
const JOB_IDLE_LOG_MEM_UP_STEP_DOWN: u32 = 12;
const JOB_IDLE_LOG_LOW_MEM_P8: u32 = 13;
const JOB_IDLE_LOG_MEM_STAYS_P8: u32 = 14;
const IDLE_LOG_ARMED: u32 = 1;
const IDLE_LOG_REFUSED: u32 = 2;
const IDLE_LOG_ENTERED: u32 = 3;
const IDLE_LOG_LEFT: u32 = 4;
const IDLE_LOG_ENTER_FAILED: u32 = 5;
const IDLE_LOG_ENTER_FAILED_LOW: u32 = 6;
const IDLE_LOG_LEAVE_FAILED: u32 = 7;
const PROM_BYTES: usize = 0x40000;

pub(super) struct ClockState {
    words: [u32; 18],
    gp102: bool,
}

/// Snapshot the voltage command and active clock controllers before loading the
/// optional firmware policy. Keep the raw requests for comparison even when a
/// controller has not been initialized by the PMU yet.
#[inline(never)]
pub(super) fn read_clock_state(guard: &mut LockedGpuRegisters, gp102: bool) -> Result<ClockState, NvStatus> {
    let read = |guard: &mut LockedGpuRegisters, register| {
        let value = guard.read(register).map_err(|_| IO_ERROR)?;
        if value == u32::MAX || value & 0xfff0_0000 == 0xbad0_0000 {
            return Err(IO_ERROR);
        }
        Ok(value)
    };
    let mut state = [0; 18];
    state[0] = read(guard, gp107_voltage::VID_PERIOD_REGISTER)?;
    state[1] = read(guard, gp107_voltage::VID_DUTY_REGISTER)?;
    for (pair, base) in state[2..].chunks_exact_mut(2).zip(FLL_BASES) {
        pair[0] = read(guard, base)? & FLL_LOCK_ENABLED;
        pair[1] = read(guard, base + 0x58)?;
    }
    if gp102 {
        for (pair, &(_, _, base)) in state[10..].chunks_exact_mut(2).zip(&FLL_CONTROLLERS[2..6]) {
            pair[0] = read(guard, base)? & FLL_LOCK_ENABLED;
            pair[1] = read(guard, base + 0x58)?;
        }
    }
    Ok(ClockState { words: state, gp102 })
}

#[inline(never)]
pub(super) fn verify_clock_state(
    guard: &mut LockedGpuRegisters,
    state: &ClockState,
) -> Result<(), NvStatus> {
    let observed = read_clock_state(guard, state.gp102)?;
    for (actual, expected) in observed.words.iter().zip(&state.words) {
        // Compare individual words so LLVM does not emit a kernel GOT memcmp.
        if unsafe { core::ptr::read_volatile(actual) } != *expected {
            return Err(INVALID_STATE);
        }
    }
    Ok(())
}

unsafe extern "C" {
    fn nv_rs_gp10x_mclk_p0() -> u32;
    fn nv_rs_gp10x_mclk_p0_gen() -> u32;
    fn nv_rs_gp10x_mclk_latch_log(pci: *mut core::ffi::c_void);
    fn nv_rs_gp10x_fan_pmu() -> u32;
    fn nv_rs_fan_dry_run_log(
        pci: *mut c_void, pci_id: u32, pwm_cfg0: u32, therm_ref: u32, class_id: u8,
        surface_offset: u32, data: *const u8, len: usize,
    );
    fn nv_rs_fan_curve_effective_log(
        pci: *mut c_void,
        dry_run: bool,
        info: *const gp10x_fan::FanCurveInfo,
    );
    fn nv_rs_gp10x_thermal_trip_c() -> u32;
    fn nv_rs_gp10x_boost3() -> u32;
    fn nv_rs_gp10x_idle_p8() -> u32;
    fn nv_rs_gp10x_power_hold_avg() -> u32;
    fn nv_rs_gp10x_job_idle() -> u32;
    fn nv_rs_gp10x_job_idle_mem() -> u32;
    fn nv_rs_gp10x_job_idle_log(pci: *mut c_void, event: u32, a: u32, b: u32);
    fn nv_rs_gp10x_power_hold_log(pci: *mut c_void, event: u32, limit_mw: u32, value: u32);
    fn nv_rs_idle_pstate_delay_s() -> u32;
    fn nv_rs_gp10x_idle_log(pci: *mut c_void, event: u32, status: u32, khz: *const u32);
    fn nv_rs_gp10x_boost3_inject_fault() -> u32;
    fn nv_rs_gp10x_boost3_consume_inject_fault(observed: u32) -> bool;
    fn nv_rs_gp10x_boost3_power_invalid_log(
        pci: *mut c_void,
        bad_mw: u32,
        min_mw: u32,
        max_mw: u32,
        fallback_mw: u32,
    );
    fn nv_rs_gp10x_boost3_off_log(pci: *mut c_void, reason: u32, detail: *const u32);
    fn nv_rs_gp10x_boost3_power_unmet_log(
        pci: *mut c_void,
        limit_mw: u32,
        draw_mw: u32,
        gpc_mhz: u32,
        volt_mv: u32,
    );
    fn nv_rs_gp10x_thermal_target_invalid_log(
        pci: *mut c_void,
        from_map: bool,
        bad_c: u32,
        min_c: u32,
        vbios_c: u32,
    );
    fn nv_rs_gp10x_thermal_target_applied_log(pci: *mut c_void, eff_c: u32, vbios_c: u32);
    fn nv_rs_gp10x_boost3_max_mv_invalid_log(
        pci: *mut c_void,
        from_map: bool,
        bad_mv: u32,
        min_mv: u32,
        max_mv: u32,
    );
    fn nv_rs_gp10x_boost3_max_mv_applied_log(
        pci: *mut c_void,
        cap_mv: u32,
        top_gpc_mhz: u32,
        top_volt_mv: u32,
    );
    fn nv_rs_runtime_set_fast_tick(pci: *mut c_void, fast: bool);
    fn nv_rs_os_busy_us(microseconds: u32);
}

/// `(note, register)` pairs of the error-only MCLK restore fault snapshot.
static MCLK_RESTORE_FAULT_REGISTERS: [(u32, u32); 9] = [
    (0x4c47_01e1, 0x0040_0700),
    (0x4c47_01e2, 0x0040_0100),
    (0x4c47_01e3, 0x0040_0110),
    (0x4c47_01e4, 0x0000_2100),
    (0x4c47_01e5, 0x0000_259c),
    (0x4c47_01e6, 0x0010_0e60),
    (0x4c47_01e7, 0x0010_a100),
    (0x4c47_01e8, 0x0010_a04c),
    (0x4c47_01e9, 0x0010_a008),
];

const GATING_REGISTERS: [u32; 4] = [
    pmu_ls_start::GATING_FIRST[0].0,
    pmu_ls_start::GATING_FIRST[1].0,
    pmu_ls_start::GATING_FIRST[2].0,
    pmu_ls_start::GATING_SECOND.0,
];

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(super) enum StartError {
    Init(i32),
    Stop(i32),
}

pub(super) fn errno(status: NvStatus) -> i32 {
    match status {
        pmu_ls_start::TIMEOUT => -110,
        NvStatus::NOT_SUPPORTED => -95,
        NvStatus::INVALID_ARGUMENT => -22,
        NvStatus::INSUFFICIENT_RESOURCES => -12,
        _ => -5,
    }
}

fn prepare(
    aperture: &mut Aperture<'_>,
    framebuffer: Framebuffer,
    saved_gating: &mut [u32; GATING_REGISTERS.len()],
) -> Result<ImageBuffer, StartError> {
    if Framebuffer::place(framebuffer.instance, framebuffer.end) != Ok(framebuffer) {
        return Err(StartError::Init(-22));
    }

    let mut tables =
        ImageBuffer::allocate(gp107_pmu_init::INSTANCE_BYTES as usize).map_err(StartError::Init)?;
    instance_image(
        framebuffer.instance,
        framebuffer.surface,
        gp107_pmu_init::SURFACE_VA,
        gp107_pmu_init::SURFACE_BYTES as usize,
        0,
        tables.bytes_mut(),
    )
    .map_err(StartError::Init)?;
    // NVIDIA's _nv052304rm programs an inclusive 0x23ff_ffff limit on GP107
    // for the PMU instance. The shared image builder uses the GR VA limit.
    tables.bytes_mut()[0x208..0x210].copy_from_slice(&pmu_bar2::VA_LIMIT.to_le_bytes());

    // Remove any previous framebuffer contents, including the INIT slot, before
    // a Falcon can use this instance. The caller already saved these pages.
    for address in (framebuffer.instance..framebuffer.end).step_by(4) {
        aperture.write(address, 0).map_err(StartError::Init)?;
    }
    for (register, value) in GATING_REGISTERS.into_iter().zip(saved_gating) {
        *value = super::read_pri_status(aperture.guard, register).map_err(StartError::Init)?;
    }
    Ok(tables)
}

fn inputs(framebuffer: Framebuffer) -> pmu_ls_start::Inputs {
    pmu_ls_start::Inputs {
        instance_address: framebuffer.instance,
        surface_address: framebuffer.surface,
        surface_bytes: gp107_pmu_init::SURFACE_BYTES,
        buffer: false,
        boot_vector: BOOT_VECTOR,
        os_version: OS_WORD,
        gpu_90c: false,
        gpu_916: false,
        gpu_6d59: false,
        argument_cb0: 0,
        // GP107's PMU+2f8 returns immediately and the GCX child with
        // GPU+998 clear has no access. The GV100 prefix reads scratch here.
        gcx: false,
        // NVIDIA's GP107 driver reapplies both PMU gating tables after the CPU start.
        lpwr_gating: true,
        second_surface: false,
    }
}

pub(super) fn read_vin_fuses(
    guard: &mut LockedGpuRegisters,
    gp102: bool,
) -> Result<gp107_clock_vin::Fuses, i32> {
    Ok(gp107_clock_vin::Fuses {
        // nvgpu@1ae0167 hw_fuse_gp106.h:139-258 (fuse_vin_cal_*_r).
        revision: guard.read(0x2164c)?,
        gpc0: guard.read(0x21650)?,
        gpc1: guard.read(0x21654)?,
        gpc2: if gp102 { guard.read(0x21658)? } else { 0 },
        gpc3: if gp102 { guard.read(0x2165c)? } else { 0 },
        gpc4: if gp102 { guard.read(0x21660)? } else { 0 },
        gpc5: if gp102 { guard.read(0x21664)? } else { 0 },
        shared: guard.read(0x21668)?,
        sram: guard.read(0x2166c)?,
    })
}

pub(super) struct BoardGroups {
    gp102: bool,
    voltage: ImageBuffer,
    clock: ClockBoard,
}

struct ClockBoard {
    groups: ImageBuffer,
    rom: ImageBuffer,
}

struct ClockTables<'a> {
    fll: &'a [u8],
    points: &'a [u8],
    rom: &'a [u8],
}

pub(super) struct RuntimeClock {
    storage: ImageBuffer,
}

struct RuntimeClockData {
    hardware: ClockHardware,
    boost: gp107_boost::State,
    owners: KernelVec<Option<BoostOwner>>,
}

struct BoostOwner {
    client: u32,
    handle: u32,
    state: gp107_boost::Owner,
}

struct ClockHardware {
    gp102: bool,
    fll: ImageBuffer,
    rom: Option<ImageBuffer>,
    vid: gp107_voltage::ThermalVid,
    baseline: OperatingPoint,
    peak: OperatingPoint,
    current: OperatingPoint,
    highest_target: u32,
    voltage_changed: bool,
    clock_changed: bool,
    raised: bool,
    fll_restore_accepted: bool,
    voltage_restore_accepted: bool,
    rollback_retries: u8,
    packet: ImageBuffer,
    seq_buf: Option<ImageBuffer>,
    mclk_gen: gp10x_mclk_p0::MclkGenState,
    mclk_init_done: bool,
    mclk_p0_active: bool,
    mclk_restore_failed: bool,
    mclk_active_subp0: u8,
    /// Set immediately before the first FBPA/FBIO/SEQ write of an MCLK operation.
    mclk_touched: bool,
    mclk_scope_checked: bool,
    mclk_supported: bool,
    thermal_guard: gp10x_mclk_p0::ThermalGuard,
    thermal_last_sample_ns: u64,
    boost_tick_last_ns: u64,
    boost3: Option<Boost3Box>,
    idle: gp10x_idle::IdleFloor,
    idle_minimums: Option<FllClocks>,
}

struct Boost3Box {
    storage: ImageBuffer,
}

impl Boost3Box {
    #[inline(never)]
    #[allow(clippy::too_many_arguments)]
    fn new(
        cfg: gp10x_boost3::Boost3VbiosConfig,
        vrel_uv: u32,
        rated_point: OperatingPoint,
        ladder: ImageBuffer,
        vf_status: ImageBuffer,
        vfe_get_buf: ImageBuffer,
        pmgr_status: ImageBuffer,
        last_refresh_ns: u64,
        last_logged_khz: u32,
    ) -> Result<Self, NvStatus> {
        let storage = ImageBuffer::allocate(core::mem::size_of::<Boost3State>())
            .map_err(|_| NvStatus::INSUFFICIENT_RESOURCES)?;
        let ptr = storage.ptr.as_ptr().cast::<Boost3State>();
        let init_rated_idx = unsafe {
            (&*ladder.ptr.as_ptr().cast::<gp10x_boost3::Boost3Ladder>()).rated_idx()
        };
        let mut init_gov = gp10x_boost3::Boost3Governor::new();
        init_gov.reset_at(init_rated_idx);
        unsafe {
            core::ptr::addr_of_mut!((*ptr).cfg).write(cfg);
            core::ptr::addr_of_mut!((*ptr).vrel_uv).write(vrel_uv);
            core::ptr::addr_of_mut!((*ptr).rated_point).write(rated_point);
            core::ptr::addr_of_mut!((*ptr).gov).write(init_gov);
            core::ptr::addr_of_mut!((*ptr).ladder).write(ladder);
            core::ptr::addr_of_mut!((*ptr).vf_status).write(vf_status);
            core::ptr::addr_of_mut!((*ptr).vfe_get_buf).write(vfe_get_buf);
            core::ptr::addr_of_mut!((*ptr).pmgr_status).write(pmgr_status);
            core::ptr::addr_of_mut!((*ptr).hold).write(gp10x_boost3::PowerHold::new());
            core::ptr::addr_of_mut!((*ptr).job_idle).write(gp10x_idle::JobIdle::new());
            core::ptr::addr_of_mut!((*ptr).job_mem_lowered).write(false);
            core::ptr::addr_of_mut!((*ptr).last_step_ns).write(0);
            core::ptr::addr_of_mut!((*ptr).last_refresh_ns).write(last_refresh_ns);
            core::ptr::addr_of_mut!((*ptr).last_logged_khz).write(last_logged_khz);
            core::ptr::addr_of_mut!((*ptr).fast_tick_on).write(false);
            core::ptr::addr_of_mut!((*ptr).faulted).write(false);
            core::ptr::addr_of_mut!((*ptr).retire_requested).write(false);
            core::ptr::addr_of_mut!((*ptr).inject_transition_56).write(false);
            core::ptr::addr_of_mut!((*ptr).last_invalid_power_limit_mw).write(0);
            core::ptr::addr_of_mut!((*ptr).last_unmet_power_limit_mw).write(0);
            core::ptr::addr_of_mut!((*ptr).last_thermal_map_warn_gen).write(0);
            core::ptr::addr_of_mut!((*ptr).last_invalid_thermal_target_c).write(0);
            core::ptr::addr_of_mut!((*ptr).last_applied_thermal_target_c).write(0);
            core::ptr::addr_of_mut!((*ptr).last_volt_map_warn_gen).write(0);
            core::ptr::addr_of_mut!((*ptr).last_invalid_max_mv).write(0);
            core::ptr::addr_of_mut!((*ptr).last_applied_max_mv).write(0);
        }
        Ok(Self { storage })
    }
}

impl core::ops::Deref for Boost3Box {
    type Target = Boost3State;
    fn deref(&self) -> &Self::Target {
        unsafe { &*self.storage.ptr.as_ptr().cast::<Boost3State>() }
    }
}

impl core::ops::DerefMut for Boost3Box {
    fn deref_mut(&mut self) -> &mut Self::Target {
        unsafe { &mut *self.storage.ptr.as_ptr().cast::<Boost3State>() }
    }
}

impl Drop for Boost3Box {
    fn drop(&mut self) {
        unsafe {
            core::ptr::drop_in_place(self.storage.ptr.as_ptr().cast::<Boost3State>());
        }
    }
}

fn boost3_off_log(io: &mut PmuIo<'_, '_>, reason: gp10x_boost3::Boost3Refusal) {
    let detail = [0u32; 4];
    unsafe {
        nv_rs_gp10x_boost3_off_log(io.aperture.guard.pci_token(), reason as u32, detail.as_ptr());
    }
}

/// Takes a one-shot fault-injection mode: true only if the parameter still held `mode`
/// and this call cleared it. A mode written in between is left for the next tick.
fn consume_inject_fault(mode: gp10x_boost3::Boost3InjectFault) -> bool {
    unsafe { nv_rs_gp10x_boost3_consume_inject_fault(mode as u32) }
}

/// The idle power sample taken while Boost 3.0 was set up, published once the runtime
/// clock that will clear it again exists.
struct Boost3FirstSample {
    power_mw: u32,
    power_cap_mw: u32,
}

struct Boost3State {
    cfg: gp10x_boost3::Boost3VbiosConfig,
    vrel_uv: u32,
    rated_point: OperatingPoint,
    gov: gp10x_boost3::Boost3Governor,
    hold: gp10x_boost3::PowerHold,
    job_idle: gp10x_idle::JobIdle,
    job_mem_lowered: bool,
    ladder: ImageBuffer,
    vf_status: ImageBuffer,
    vfe_get_buf: ImageBuffer,
    pmgr_status: ImageBuffer,
    last_step_ns: u64,
    last_refresh_ns: u64,
    last_logged_khz: u32,
    fast_tick_on: bool,
    faulted: bool,
    /// A fail-closed step-down could not be confirmed; see `FailClosedOutcome::unconfirmed`.
    retire_requested: bool,
    inject_transition_56: bool,
    last_invalid_power_limit_mw: u32,
    last_unmet_power_limit_mw: u32,
    last_thermal_map_warn_gen: u32,
    last_invalid_thermal_target_c: u32,
    last_applied_thermal_target_c: u32,
    last_volt_map_warn_gen: u32,
    last_invalid_max_mv: u32,
    last_applied_max_mv: u32,
}

impl Boost3State {
    fn ladder(&self) -> &gp10x_boost3::Boost3Ladder {
        unsafe { &*self.ladder.ptr.as_ptr().cast::<gp10x_boost3::Boost3Ladder>() }
    }

    fn rated_point(&self) -> OperatingPoint {
        self.ladder().rated_point().unwrap_or(self.rated_point)
    }

    #[inline(never)]
    fn effective_power_limit_mw(&mut self, io: &PmuIo<'_, '_>) -> u32 {
        let pci = io.aperture.guard.pci_token();
        let stored_mw = crate::rmapi_node::gp10x_stored_power_limit_mw(pci);
        match gp10x_boost3::resolve_power_limit_mw(
            self.cfg.min_power_mw,
            self.cfg.rated_power_mw,
            self.cfg.max_power_mw,
            stored_mw,
        ) {
            Ok(mw) => {
                self.last_invalid_power_limit_mw = 0;
                mw
            }
            Err(bad_mw) => {
                if self.last_invalid_power_limit_mw != bad_mw {
                    self.last_invalid_power_limit_mw = bad_mw;
                    io.note(0x4c47_0277, bad_mw);
                    unsafe {
                        nv_rs_gp10x_boost3_power_invalid_log(
                            pci,
                            bad_mw,
                            self.cfg.min_power_mw,
                            self.cfg.max_power_mw,
                            self.cfg.rated_power_mw,
                        );
                    }
                }
                self.cfg.rated_power_mw
            }
        }
    }

    #[inline(never)]
    fn effective_thermal_target_c(&mut self, io: &PmuIo<'_, '_>) -> u32 {
        let pci = io.aperture.guard.pci_token();
        let vbios_c = self.cfg.thermal_target_c;
        let Some((raw_c, from_map)) = crate::adapter_start::effective_gp10x_thermal_target_c_raw(
            pci,
            &mut self.last_thermal_map_warn_gen,
        ) else {
            self.last_applied_thermal_target_c = 0;
            return vbios_c;
        };
        match gp10x_boost3::resolve_thermal_target_c(vbios_c, raw_c) {
            Ok(eff_c) => {
                self.last_invalid_thermal_target_c = 0;
                if raw_c != 0 {
                    if self.last_applied_thermal_target_c != eff_c {
                        self.last_applied_thermal_target_c = eff_c;
                        io.note(0x4c47_027b, eff_c);
                        unsafe { nv_rs_gp10x_thermal_target_applied_log(pci, eff_c, vbios_c) };
                    }
                } else {
                    self.last_applied_thermal_target_c = 0;
                }
                eff_c
            }
            Err(_) => {
                self.last_applied_thermal_target_c = 0;
                if self.last_invalid_thermal_target_c != raw_c {
                    self.last_invalid_thermal_target_c = raw_c;
                    io.note(0x4c47_027a, raw_c);
                    unsafe {
                        nv_rs_gp10x_thermal_target_invalid_log(
                            pci,
                            from_map,
                            raw_c,
                            gp10x_boost3::MIN_USER_THERMAL_TARGET_C,
                            vbios_c,
                        );
                    }
                }
                vbios_c
            }
        }
    }

    #[inline(never)]
    fn effective_voltage_cap_uv(&mut self, io: &PmuIo<'_, '_>) -> u32 {
        let pci = io.aperture.guard.pci_token();
        let stock_uv = self.vrel_uv.min(gp10x_boost3::MAX_BOOST3_VOLTAGE_UV);
        let Some((raw_mv, from_map)) = crate::adapter_start::effective_gp10x_boost3_max_mv_raw(
            pci,
            &mut self.last_volt_map_warn_gen,
        ) else {
            self.last_applied_max_mv = 0;
            return stock_uv;
        };
        // Against the live rated voltage, which the curve refresh moves with temperature: a
        // ceiling the rated point has risen above is not enforced (the governor never goes
        // below rated), so it must be reported as invalid rather than as applied.
        let rated = self.rated_point();
        let rated_uv = rated.rail.target_uv;
        match gp10x_boost3::resolve_voltage_cap_uv(self.vrel_uv, rated_uv, raw_mv) {
            Ok(eff_uv) => {
                self.last_invalid_max_mv = 0;
                if raw_mv != 0 {
                    if self.last_applied_max_mv != raw_mv {
                        self.last_applied_max_mv = raw_mv;
                        let cap_idx = self.ladder().cap_index_for_voltage(eff_uv);
                        let top = self.ladder().get(cap_idx).unwrap_or(rated);
                        io.note(0x4c47_027d, eff_uv);
                        unsafe {
                            nv_rs_gp10x_boost3_max_mv_applied_log(
                                pci,
                                raw_mv,
                                top.clocks.gpc_khz / 2000,
                                top.rail.target_uv / 1000,
                            );
                        }
                    }
                } else {
                    self.last_applied_max_mv = 0;
                }
                eff_uv
            }
            Err(_) => {
                self.last_applied_max_mv = 0;
                if self.last_invalid_max_mv != raw_mv {
                    self.last_invalid_max_mv = raw_mv;
                    io.note(0x4c47_027c, raw_mv);
                    unsafe {
                        nv_rs_gp10x_boost3_max_mv_invalid_log(
                            pci,
                            from_map,
                            raw_mv,
                            rated_uv.div_ceil(1000),
                            gp10x_boost3::MAX_BOOST3_VOLTAGE_MV,
                        );
                    }
                }
                stock_uv
            }
        }
    }
}

struct ClockGroup {
    class: u8,
    offset: u32,
    bytes: usize,
    scratch: usize,
}

const CLOCK_GROUPS: [ClockGroup; 6] = [
    ClockGroup {
        class: 1,
        offset: 0x079d30,
        bytes: gp107_clock_domains::GROUP_BYTES,
        scratch: 0x190,
    },
    ClockGroup {
        class: 2,
        offset: 0x07f3f0,
        bytes: gp107_clock_programs::GROUP_BYTES,
        scratch: 0xb0,
    },
    ClockGroup {
        class: 3,
        offset: 0x079500,
        bytes: gp107_clock_vin::GROUP_BYTES,
        scratch: 0x40,
    },
    ClockGroup {
        class: 4,
        offset: 0x07ebc0,
        bytes: gp107_clock_fll::GROUP_BYTES,
        scratch: 0x40,
    },
    ClockGroup {
        class: 5,
        offset: 0x08a370,
        bytes: gp107_clock_points::GROUP_BYTES,
        scratch: 0x110,
    },
    ClockGroup {
        class: 6,
        offset: 0x07cfa0,
        bytes: gp107_clock_control::GROUP_BYTES,
        scratch: 0xe0,
    },
];

const VFE_GROUPS: [ClockGroup; 2] = [
    ClockGroup {
        class: 0x19,
        offset: 0x1a23b0,
        bytes: gp107_clock_vfe::VARIABLE_GROUP_BYTES,
        scratch: 0x1e0,
    },
    ClockGroup {
        class: 0x1a,
        offset: 0x15a2a0,
        bytes: gp107_clock_vfe::EQUATION_GROUP_BYTES,
        scratch: 0x110,
    },
];

const THERMAL_GROUPS: [ClockGroup; 2] = [
    ClockGroup {
        class: 0x22,
        offset: 0x03c4b0,
        bytes: gp107_clock_thermal::DEVICE_GROUP_BYTES,
        scratch: 0x20,
    },
    ClockGroup {
        class: 0x23,
        offset: 0x0394b0,
        bytes: gp107_clock_thermal::CHANNEL_GROUP_BYTES,
        scratch: 0x30,
    },
];

impl BoardGroups {
    fn from_image(image: ImageBuffer, fuses: &gp107_clock_vin::Fuses, gp102: bool, boost3_delta_khz: i32) -> Result<Self, i32> {
        let mut voltage = ImageBuffer::allocate(gp107_voltage::GROUP_BYTES)?;
        gp107_voltage::serialize_groups(image.bytes(), voltage.bytes_mut()).map_err(errno)?;
        let clock = ClockBoard { groups: Self::make_clock_groups(image.bytes(), fuses, boost3_delta_khz)?, rom: image };
        Ok(Self { voltage, clock, gp102 })
    }

    pub(super) fn is_gp102(&self) -> bool { self.gp102 }

    /// Read the board's own legacy image from ACPI before locking its BAR.
    #[inline(never)]
    pub(super) unsafe fn from_board_rom(
        pci: *mut c_void,
        fuses: &gp107_clock_vin::Fuses,
        gp102: bool,
    ) -> Result<Self, i32> {
        unsafe {
            let image = Self::acquire_board_rom(pci)?;
            let mut voltage = ImageBuffer::allocate(gp107_voltage::GROUP_BYTES)?;
            gp107_voltage::serialize_groups(image.bytes(), voltage.bytes_mut()).map_err(errno)?;
            gp107_voltage::ThermalVid::from_groups(voltage.bytes()).map_err(errno)?;
            let clock = ClockBoard {
                groups: Self::make_clock_groups(image.bytes(), fuses, 0)?,
                rom: image,
            };
            Ok(Self { voltage, clock, gp102 })
        }
    }

    /// Read the board VBIOS from BAR0 PROM (0x300000..0x340000) and assemble its
    /// runtime image (skipping UEFI 0x03) when ACPI `_ROM` is unavailable.
    #[inline(never)]
    pub(super) fn from_prom(
        guard: &mut LockedGpuRegisters, fuses: &gp107_clock_vin::Fuses,
    ) -> Result<Self, i32> {
        let mut raw = ImageBuffer::allocate(PROM_BYTES)?;
        for (index, chunk) in raw.bytes_mut().chunks_exact_mut(4).enumerate() {
            let word = guard.read(PROM_BASE + (index as u32) * 4)?;
            nv_rs_core::le::idx::put_u32_opaque(chunk, 0, word);
        }
        let mut assembled = ImageBuffer::allocate(PROM_BYTES)?;
        let len = gp107_voltage::assemble_prom_image(raw.bytes(), assembled.bytes_mut())
            .map_err(errno)?;
        drop(raw);
        let mut image = ImageBuffer::allocate(len)?;
        nv_rs_core::le::idx::copy(image.bytes_mut(), &assembled.bytes()[..len]);
        drop(assembled);
        let boost3_delta_khz = if gp10x_boost3::Boost3Mode::from_param(unsafe { nv_rs_gp10x_boost3() })
            == gp10x_boost3::Boost3Mode::Enable
        {
            let boot0 = guard.read(0x0000_0000)?;
            let pci_id = guard.read(gp10x_mclk_p0::PCI_CONFIG_MIRROR)?;
            gp10x_boost3::Boost3VbiosConfig::from_rom(image.bytes(), boot0, pci_id)
                .map_or(0, |cfg| cfg.factory_delta_khz)
        } else {
            0
        };
        Self::from_image(image, fuses, true, boost3_delta_khz)
    }

    unsafe fn acquire_board_rom(pci: *mut c_void) -> Result<ImageBuffer, i32> {
        unsafe {
            unsafe extern "C" {
                fn nv_rs_board_rom_source(
                    pci: *mut c_void,
                    device: *mut u16,
                    acpi: *mut bool,
                ) -> i32;
                fn nv_rs_board_pci_rom(
                    pci: *mut c_void,
                    dst: *mut u8,
                    capacity: usize,
                    copied: *mut usize,
                ) -> i32;
            }
            let mut device = 0;
            let mut acpi = false;
            let rc = nv_rs_board_rom_source(pci, &mut device, &mut acpi);
            if rc != 0 {
                return Err(rc);
            }
            if acpi {
                let mut header = ImageBuffer::allocate(PAGE as usize)?;
                Self::read_rom(pci, 0, header.bytes_mut())?;
                let size = Self::board_rom_size(header.bytes(), device)?;
                let mut image = ImageBuffer::allocate(size)?;
                for (index, page) in image.bytes_mut().chunks_mut(PAGE as usize).enumerate() {
                    Self::read_rom(pci, index as u32 * PAGE as u32, page)?;
                }
                if Self::board_rom_size(image.bytes(), device)? != size {
                    return Err(-22);
                }
                Ok(image)
            } else {
                let capacity = nv_rs_core::gpu::rom_acpi::CAPACITY;
                let mut image = ImageBuffer::allocate(capacity)?;
                let mut copied = 0;
                let rc =
                    nv_rs_board_pci_rom(pci, image.bytes_mut().as_mut_ptr(), capacity, &mut copied);
                if rc != 0 {
                    return Err(rc);
                }
                let bytes = image.bytes().get(..copied).ok_or(-22)?;
                let size = Self::board_rom_size(bytes, device)?;
                if size > copied {
                    return Err(-22);
                }
                image.size = size;
                Ok(image)
            }
        }
    }

    fn board_rom_size(header: &[u8], device: u16) -> Result<usize, i32> {
        if header.get(..2) != Some(&[0x55, 0xaa]) {
            return Err(-22);
        }
        let offset = header.get(0x18..0x1a).ok_or(-22)?;
        let offset = usize::from(u16::from_le_bytes([offset[0], offset[1]]));
        let pcir = header.get(offset..offset + 0x18).ok_or(-22)?;
        if pcir[..6] != *b"PCIR\xde\x10"
            || u16::from_le_bytes([pcir[6], pcir[7]]) != device
            || pcir[0x14] != 0
        {
            return Err(-95);
        }
        let size = usize::from(u16::from_le_bytes([pcir[0x10], pcir[0x11]])) * 512;
        if !(PAGE as usize..=nv_rs_core::gpu::rom_acpi::CAPACITY).contains(&size)
            || offset + 0x18 > size
        {
            return Err(-22);
        }
        Ok(size)
    }

    #[inline(never)]
    fn make_clock_groups(
        rom: &[u8], fuses: &gp107_clock_vin::Fuses, boost3_delta_khz: i32,
    ) -> Result<ImageBuffer, i32> {
        let domains = gp107_clock_domains::ClockDomains::from_rom(rom).map_err(errno)?;
        let programs = gp107_clock_programs::ClockPrograms::from_rom(rom).map_err(errno)?;
        let vfe_bytes = VFE_GROUPS.iter().map(|group| group.bytes).sum();
        let thermal_bytes = THERMAL_GROUPS.iter().map(|group| group.bytes).sum();
        let clock_bytes: usize = CLOCK_GROUPS.iter().map(|group| group.bytes).sum();
        let mut groups = ImageBuffer::allocate(vfe_bytes + thermal_bytes + clock_bytes)?;
        let (vfe, rest) = groups.bytes_mut().split_at_mut(vfe_bytes);
        let (thermal, mut rest) = rest.split_at_mut(thermal_bytes);
        Self::make_vfe_groups(rom, &programs, vfe)?;
        Self::make_thermal_groups(rom, thermal)?;
        for group in &CLOCK_GROUPS {
            let (payload, tail) = rest.split_at_mut(group.bytes);
            rest = tail;
            match group.class {
                1 => domains.serialize_group_with_gpc_delta(payload, boost3_delta_khz),
                2 => programs.serialize_group(&domains, gp107_clock_fll::LUT_POINTS, payload),
                3 => gp107_clock_vin::serialize_group(rom, fuses, payload),
                4 => {
                    gp107_clock_fll::serialize_group(rom, &domains, payload).map_err(errno)?;
                    for (domain, id) in FLL_READBACK {
                        gp107_clock_fll::frequency_scale(payload, domain, Some(id)).map_err(errno)?;
                    }
                    Ok(())
                }
                5 => gp107_clock_points::serialize_group(&programs, &domains, payload),
                6 => gp107_clock_control::serialize_group(rom, &domains, payload),
                _ => Err(INVALID_STATE),
            }
            .map_err(errno)?;
        }
        Ok(groups)
    }

    #[inline(never)]
    fn make_vfe_groups(
        rom: &[u8],
        programs: &gp107_clock_programs::ClockPrograms<'_>,
        groups: &mut [u8],
    ) -> Result<(), i32> {
        let vfe = gp107_clock_vfe::ClockVfe::from_rom(rom).map_err(errno)?;
        programs.validate_vfe(&vfe).map_err(errno)?;
        let (variables, equations) = groups.split_at_mut(gp107_clock_vfe::VARIABLE_GROUP_BYTES);
        // Variable dependencies walk the complete equation graph, rejecting
        // missing or unsupported branch targets before any group is submitted.
        vfe.serialize_variables(variables).map_err(errno)?;
        vfe.serialize_equations(equations).map_err(errno)
    }

    #[inline(never)]
    fn make_thermal_groups(rom: &[u8], groups: &mut [u8]) -> Result<(), i32> {
        let thermal = gp107_clock_thermal::ClockThermal::from_rom(rom).map_err(errno)?;
        let (devices, channels) = groups.split_at_mut(gp107_clock_thermal::DEVICE_GROUP_BYTES);
        thermal.serialize_devices(devices).map_err(errno)?;
        thermal.serialize_channels(channels).map_err(errno)
    }

    unsafe fn read_rom(pci: *mut c_void, offset: u32, bytes: &mut [u8]) -> Result<(), i32> {
        unsafe {
            unsafe extern "C" {
                fn nv_rs_rom_acpi_read(
                    pci: *mut c_void,
                    offset: u32,
                    bytes: u32,
                    destination: *mut c_void,
                    status: *mut u32,
                ) -> i32;
            }
            let mut result = IO_ERROR.0;
            let error = nv_rs_rom_acpi_read(
                pci,
                offset,
                bytes.len() as u32,
                bytes.as_mut_ptr().cast(),
                &mut result,
            );
            if error != 0 {
                return Err(error);
            }
            if result == NvStatus::OK.0 {
                Ok(())
            } else {
                Err(errno(NvStatus(result)))
            }
        }
    }

    #[inline(never)]
    fn try_load_fan(
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
        rom: &[u8],
        dry_run: bool,
        fan_loaded: &mut bool,
    ) -> Result<bool, NvStatus> {
        let pci_id = io.register(gp10x_mclk_p0::PCI_CONFIG_MIRROR)?;
        let pwm_cfg0 = io.register(gp10x_fan::PWM_CONFIG_REG)?;
        let therm_ref = io.register(gp10x_fan::THERM_REF_REG)?;
        let mut tables = match gp10x_fan::FanTables::from_rom(rom, pci_id, pwm_cfg0, therm_ref) {
            Ok(tables) => tables,
            Err(reason) => {
                io.note(0x4c47_0220, reason as u32);
                return Ok(false);
            }
        };
        let pci = io.aperture.guard.pci_token();
        let applied_curve = match crate::adapter_start::effective_gp10x_fan_curve(pci) {
            // Refused for a VBIOS policy with a knot above the fit horizon: the VBIOS curve
            // is uploaded and reported as such.
            Ok(Some(curve)) if !tables.apply_custom_curve(&curve) => {
                io.note(0x4c47_0234, 0);
                None
            }
            Ok(Some(curve)) => {
                let eff = tables.effective_curve();
                let tj_mid_c = ((eff.tj_mid_24_8 + 128) >> 8).clamp(0, 255) as u32;
                let mid_pct = eff.eval_pwm_pct(tj_mid_c as u8);
                io.note(
                    0x4c47_0228,
                    (u32::from(eff.pwm_min_pct) << 16) | (tj_mid_c << 8) | u32::from(mid_pct),
                );
                Some(curve)
            }
            Ok(None) => None,
            Err((err, from_map)) => {
                io.note(0x4c47_0227, (err as u32) | if from_map { 0x100 } else { 0 });
                None
            }
        };
        let mut info = gp10x_fan::FanCurveInfo::zeroed();
        tables.effective_curve().fill_summary_info(applied_curve.as_ref(), &mut info);
        let info = &info;
        io.log_fan_curve_effective(dry_run, info);

        let mut cooler = ImageBuffer::allocate(gp10x_fan::COOLER_GROUP_BYTES)
            .map_err(|_| NvStatus::INSUFFICIENT_RESOURCES)?;
        let mut policy = ImageBuffer::allocate(gp10x_fan::POLICY_GROUP_BYTES)
            .map_err(|_| NvStatus::INSUFFICIENT_RESOURCES)?;
        tables.serialize_cooler(cooler.bytes_mut())?;
        tables.serialize_policy(policy.bytes_mut())?;

        if dry_run {
            io.log_fan_dry_run(
                pci_id,
                pwm_cfg0,
                therm_ref,
                gp10x_fan::CLASS_COOLER,
                gp10x_fan::COOLER_SURFACE_OFFSET,
                cooler.bytes(),
            );
            io.log_fan_dry_run(
                pci_id,
                pwm_cfg0,
                therm_ref,
                gp10x_fan::CLASS_POLICY,
                gp10x_fan::POLICY_SURFACE_OFFSET,
                policy.bytes(),
            );
            return Ok(false);
        }

        if let Err(status) = Self::upload_group(
            io,
            transport,
            gp10x_fan::UNIT_FAN,
            gp10x_fan::CLASS_COOLER,
            gp10x_fan::COOLER_SURFACE_OFFSET,
            gp10x_fan::COOLER_SCRATCH_BYTES,
            cooler.bytes(),
            0x4c47_0221,
        ) {
            return if transport.has_failed() { Err(status) } else { Ok(false) };
        }
        if let Err(status) = Self::upload_group(
            io,
            transport,
            gp10x_fan::UNIT_FAN,
            gp10x_fan::CLASS_POLICY,
            gp10x_fan::POLICY_SURFACE_OFFSET,
            gp10x_fan::POLICY_SCRATCH_BYTES,
            policy.bytes(),
            0x4c47_0222,
        ) {
            return if transport.has_failed() { Err(status) } else { Ok(false) };
        }
        let mut load_rpc = gp10x_fan::build_load_rpc(true);
        let executed = transport.execute_on(io, pmu_fbq::Queue::Low, &mut load_rpc);
        if let Ok(status) = executed {
            io.note(0x4c47_0223, status.0);
        }
        // A submitted LOAD whose reply retired before `execute_on` failed (IRQ
        // clear) leaves no transport failure flag. Record it before returning
        // so `release_fan` unloads the policy or stop resets the Falcon.
        // The hwmon summary is published only for an acknowledged OK reply.
        let mut accounting = gp10x_fan::FanLoadAccounting {
            fan_loaded: *fan_loaded,
            reset_on_stop: false,
        };
        let publish = accounting.after_load(
            executed,
            transport.last_execute_published(),
            transport.has_failed(),
        );
        *fan_loaded = accounting.fan_loaded;
        if let Ok(true) = publish {
            crate::rmapi_node::gp10x_publish_fan_curve(pci, Some(info));
        }
        publish
    }

    /// Unloads the fan policy. The hwmon summary is cleared only once the PMU has
    /// acknowledged the unload: until then the uploaded curve may still be running.
    fn unload_fan(
        io: &mut PmuIo<'_, '_>, transport: &mut pmu_fbq::Transport,
    ) -> Result<(), NvStatus> {
        let mut unload_rpc = gp10x_fan::build_load_rpc(false);
        let status = transport.execute_on(io, pmu_fbq::Queue::Low, &mut unload_rpc)?;
        io.note(0x4c47_0224, status.0);
        if status != NvStatus::OK {
            return Err(status);
        }
        crate::rmapi_node::gp10x_publish_fan_curve(io.aperture.guard.pci_token(), None);
        Ok(())
    }

    fn note_fan_pwm(io: &mut PmuIo<'_, '_>, note_div: u32, note_duty: u32) {
        if let Ok(div) = io.register(gp10x_fan::PWM_CONFIG_REG) {
            io.note(note_div, div);
        }
        if let Ok(duty) = io.register(0x10_eb14) {
            io.note(note_duty, duty);
        }
    }

    #[inline(never)]
    fn load_tables(
        &self,
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
        fan_loaded: &mut bool,
    ) -> Result<ClockTables<'_>, NvStatus> {
        let clock = &self.clock;
        let mut rest = clock.groups.bytes();
        for (index, group) in VFE_GROUPS.iter().enumerate() {
            let (payload, tail) = rest.split_at(group.bytes);
            rest = tail;
            Self::upload_group(
                io,
                transport,
                0x13,
                group.class,
                group.offset,
                group.scratch,
                payload,
                0x4c47_0197 + index as u32,
            )?;
        }
        self.load_voltage(io, transport)?;
        for (index, group) in THERMAL_GROUPS.iter().enumerate() {
            let (payload, tail) = rest.split_at(group.bytes);
            rest = tail;
            Self::upload_group(
                io,
                transport,
                0x14,
                group.class,
                group.offset,
                group.scratch,
                payload,
                0x4c47_019f + index as u32,
            )?;
        }
        let fan_mode = if self.gp102 { gp10x_fan::FanPmuMode::from_param(unsafe { nv_rs_gp10x_fan_pmu() }) } else { gp10x_fan::FanPmuMode::Off };
        if fan_mode != gp10x_fan::FanPmuMode::Off {
            let loaded = Self::try_load_fan(
                io,
                transport,
                clock.rom.bytes(),
                fan_mode == gp10x_fan::FanPmuMode::DryRun,
                fan_loaded,
            )?;
            *fan_loaded = loaded;
        }
        let mut fll = None;
        let mut vf_points = None;
        for group in &CLOCK_GROUPS {
            let (payload, tail) = rest.split_at(group.bytes);
            rest = tail;
            Self::upload_group(
                io,
                transport,
                0x0d,
                group.class,
                group.offset,
                group.scratch,
                payload,
                0x4c47_0190 + u32::from(group.class),
            )?;
            if group.class == 5 {
                Self::load_vin(io, transport)?;
                if self.gp102 && gp10x_boost3::Boost3Mode::from_param(unsafe { nv_rs_gp10x_boost3() })
                    == gp10x_boost3::Boost3Mode::Enable
                {
                    let boot0 = io.register(0x0000_0000)?;
                    let pci_id = io.register(gp10x_mclk_p0::PCI_CONFIG_MIRROR)?;
                    if gp10x_boost3::gp102_boost3_in_scope(boot0, pci_id) {
                        Self::load_fll(io, transport)?;
                    }
                }
            }
            match group.class {
                4 => fll = Some(payload),
                5 => vf_points = Some(payload),
                _ => {}
            }
        }
        Ok(ClockTables {
            fll: fll.ok_or(INVALID_STATE)?,
            points: vf_points.ok_or(INVALID_STATE)?,
            rom: clock.rom.bytes(),
        })
    }

    #[inline(never)]
    fn note_operating_point(
        io: &PmuIo<'_, '_>,
        rom: &[u8],
        fll: &[u8],
        status: &[u8],
    ) -> Result<OperatingPoint, NvStatus> {
        let point = gp107_clock_transition::boost_operating_point(rom, fll, status)?;
        io.note(0x4c47_01a1, point.clocks.gpc_khz);
        io.note(0x4c47_01a2, point.clocks.xbar_khz);
        io.note(0x4c47_01a3, point.clocks.sys_khz);
        io.note(0x4c47_01a4, point.rail.target_uv);
        io.note(0x4c47_01a5, point.rail.minimum_uv);
        Ok(point)
    }

    fn load_vin(
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
    ) -> Result<(), NvStatus> {
        // GP107's observed CLK_LOAD subtype 2 turns on its VIN devices
        // before PERF starts evaluating the voltage-frequency curve.
        let mut request = [0u8; 0x20];
        request[1] = 0x0d;
        request[2] = 0x0a;
        request[0x10] = 2;
        request[0x14] = 0x18;
        let status = transport.execute(io, &mut request)?;
        io.note(0x4c47_01a9, status.0);
        if status == NvStatus::OK {
            Ok(())
        } else {
            Err(status)
        }
    }

    fn set_fll_requests(io: &mut PmuIo<'_, '_>, transport: &mut pmu_fbq::Transport, fll: &[u8], point: OperatingPoint, ascending: bool, packet: &mut [u8; gp107_clock_transition::REQUEST_BYTES]) -> Result<(), NvStatus> {
        if let Err(status) = Self::request_fll(io, transport, point, ascending, packet) {
            io.note(0x4c47_026c, (1u32 << 24) | (u32::from(packet[5]) << 16) | (status.0 & 0xffff));
            return Err(status);
        }
        Self::verify_fll(io, fll, point.clocks, true)
    }

    /// Lowers the GP102 logic rail to the baseline, the last step of a restore. The FLLs are
    /// read back at the baseline clocks first, also when this call did not restore them
    /// (an earlier attempt did, or the raise failed before its FLL request), as the GP107
    /// restore does: the rail never drops under clocks that are not shown to be at baseline.
    #[inline(never)]
    fn lower_gp102_rail(
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
        fll: &[u8],
        vid: &gp107_voltage::ThermalVid,
        baseline: OperatingPoint,
        packet_buf: &mut ImageBuffer,
    ) -> Result<(), NvStatus> {
        Self::verify_fll(io, fll, baseline.clocks, true)
            .inspect_err(|status| io.note(0x4c47_01b9, status.0))?;
        let packet: &mut [u8; gp107_clock_transition::REQUEST_BYTES] =
            packet_buf.bytes_mut().try_into().map_err(|_| INVALID_STATE)?;
        // The caller's flags already track the rail; this request keeps its own record.
        let mut voltage_set = false;
        let duty = Self::set_verified_voltage(io, transport, vid, baseline.rail, packet, &mut voltage_set, true)?;
        io.note(0x4c47_01a8, duty);
        Ok(())
    }

    fn load_fll(
        io: &mut PmuIo<'_, '_>, transport: &mut pmu_fbq::Transport,
    ) -> Result<(), NvStatus> {
        // Stock GP102 CLK_LOAD subtype 4 loads FLL LUTs right after VIN load (mmiotrace L800878).
        let mut request = gp10x_boost3::build_clk_load_fll_rpc();
        let status = transport.execute(io, &mut request)?;
        io.note(0x4c47_0266, status.0);
        if status == NvStatus::OK { Ok(()) } else { Err(status) }
    }

    #[inline(never)]
    fn request_fll(
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
        point: OperatingPoint,
        ascending: bool,
        packet: &mut [u8; gp107_clock_transition::REQUEST_BYTES],
    ) -> Result<(), NvStatus> {
        point
            .clocks
            .clock_request(point.rail, ascending, packet)
            .inspect_err(|status| io.note(0x4c47_01c6, status.0))?;
        let status = transport
            .execute(io, packet)
            .inspect_err(|status| io.note(0x4c47_01b8, status.0))?;
        if !ascending && status != NvStatus::OK {
            io.note(0x4c47_01c7, status.0);
        }
        if status == NvStatus::OK {
            Ok(())
        } else {
            Err(status)
        }
    }

    #[inline(never)]
    fn verify_fll(io: &mut PmuIo<'_, '_>, fll: &[u8], expected: FllClocks, gp102: bool) -> Result<(), NvStatus> {
        let start = io.clock.monotonic_ns();
        loop {
            let observed = Self::read_fll_requests(io, fll, gp102);
            if observed == Ok(expected) {
                return Ok(());
            }
            if io.clock.monotonic_ns().wrapping_sub(start) >= DEADLINE_NS {
                if gp102 { io.note(0x4c47_026c, (4u32 << 24) | (pmu_ls_start::TIMEOUT.0 & 0xffff)); }
                return match observed {
                    Ok(clocks) => {
                        io.note(0x4c47_01c0, expected.gpc_khz);
                        io.note(0x4c47_01c1, clocks.gpc_khz);
                        io.note(0x4c47_01c2, expected.xbar_khz);
                        io.note(0x4c47_01c3, clocks.xbar_khz);
                        io.note(0x4c47_01c4, expected.sys_khz);
                        io.note(0x4c47_01c5, clocks.sys_khz);
                        Err(pmu_ls_start::TIMEOUT)
                    }
                    Err(status) => Err(status),
                };
            }
            unsafe { nv_rs_os_schedule_tick() };
        }
    }

    #[inline(never)]
    fn read_fll_requests(io: &mut PmuIo<'_, '_>, fll: &[u8], gp102: bool) -> Result<FllClocks, NvStatus> {
        let read_with_scale = |io: &mut PmuIo<'_, '_>, scale: gp107_clock_fll::FllScale, base| {
            let control = super::read_pri_status(io.aperture.guard, base).map_err(|_| IO_ERROR)?;
            let request = super::read_pri_status(io.aperture.guard, base + 0x58).map_err(|_| IO_ERROR)?;
            let coefficient = ((request >> 4) & 0x1ff) as u16;
            let required = if gp102 { 1 } else { FLL_LOCK_ENABLED };
            if control & required != required || coefficient == 0 || !matches!((request >> 2) & 3, 1 | 3) {
                return Err(INVALID_STATE);
            }
            scale.coefficient_mhz(coefficient).checked_mul(1000).ok_or(INVALID_STATE)
        };
        let mut gpc_khz = None;
        for &(domain, id, base) in &FLL_CONTROLLERS[..6] {
            if !gp102 && id > 4 { continue; }
            let scale = gp107_clock_fll::frequency_scale(fll, domain, Some(id))?;
            let khz = read_with_scale(io, scale, base)?;
            if gpc_khz.is_some_and(|prev| prev != khz) {
                return Err(INVALID_STATE);
            }
            gpc_khz = Some(khz);
        }
        let gpc_khz = gpc_khz.ok_or(INVALID_STATE)?;
        let xbar_scale = gp107_clock_fll::frequency_scale(fll, XBAR2CLK, Some(2))?;
        let xbar_khz = read_with_scale(io, xbar_scale, FLL_CONTROLLERS[6].2)?;
        let sys_scale = gp107_clock_fll::frequency_scale(fll, SYS2CLK, Some(0))?;
        Ok(FllClocks {
            gpc_khz,
            xbar_khz,
            sys_khz: read_with_scale(io, sys_scale, FLL_CONTROLLERS[7].2)?,
        })
    }

    #[inline(never)]
    fn set_verified_voltage(
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
        vid: &gp107_voltage::ThermalVid,
        rail: LogicRail,
        packet: &mut [u8; gp107_clock_transition::REQUEST_BYTES],
        voltage_changed: &mut bool,
        gp102: bool,
    ) -> Result<u32, NvStatus> {
        let duty = vid.expected_duty(rail.target_uv)?;
        Self::set_logic_voltage(io, transport, rail, packet, voltage_changed, gp102)?;
        Self::verify_voltage(io, transport, vid, duty, rail.target_uv)?;
        // The latched PWM duty establishes when to start the board's analog
        // settling interval. Only then can the caller request the higher FLL.
        unsafe extern "C" {
            fn nv_rs_os_sleep_us(microseconds: u32);
        }
        unsafe { nv_rs_os_sleep_us(vid.settle_us()) };
        Ok(duty)
    }

    #[inline(never)]
    fn verify_voltage(
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
        vid: &gp107_voltage::ThermalVid,
        duty: u32,
        target_uv: u32,
    ) -> Result<(), NvStatus> {
        Self::wait_for_vid(io, vid, duty, target_uv)?;
        if Self::read_logic_voltage(io, transport)? != target_uv {
            return Err(INVALID_STATE);
        }
        Ok(())
    }

    #[inline(never)]
    fn set_logic_voltage(
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
        rail: LogicRail,
        packet: &mut [u8; gp107_clock_transition::REQUEST_BYTES],
        voltage_changed: &mut bool,
        gp102: bool,
    ) -> Result<(), NvStatus> {
        for (step, action) in [(2u32, VoltageAction::Validate), (3u32, VoltageAction::Set)] {
            rail.voltage_request(action, packet)?;
            if matches!(action, VoltageAction::Set) {
                // A lost reply cannot prove that the firmware left the rail unchanged.
                *voltage_changed = true;
            }
            let status = transport
                .execute(io, packet)
                .inspect_err(|status| io.note(0x4c47_01ca, status.0))?;
            if status != NvStatus::OK {
                if gp102 { io.note(
                    0x4c47_026c,
                    (step << 24) | (u32::from(packet[5]) << 16) | (status.0 & 0xffff),
                ); }
                return Err(status);
            }
        }
        Ok(())
    }

    fn read_logic_voltage(
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
    ) -> Result<u32, NvStatus> {
        let mut request = pmu_volt::build_volt_rail_get_voltage_rpc(0);
        let status = transport
            .execute(io, &mut request)
            .inspect_err(|status| io.note(0x4c47_01cb, status.0))?;
        if status != NvStatus::OK {
            return Err(status);
        }
        Ok(pmu_volt::parse_volt_rail_get_voltage_reply(&request))
    }

    fn read_vid(
        io: &mut PmuIo<'_, '_>,
        vid: &gp107_voltage::ThermalVid,
    ) -> Result<(u32, u32), NvStatus> {
        let period = io.register(gp107_voltage::VID_PERIOD_REGISTER)?;
        let duty = io.register(gp107_voltage::VID_DUTY_REGISTER)?;
        vid.readback(period, duty)
    }

    fn wait_for_vid(
        io: &mut PmuIo<'_, '_>,
        vid: &gp107_voltage::ThermalVid,
        duty: u32,
        uv: u32,
    ) -> Result<(), NvStatus> {
        let start = io.clock.monotonic_ns();
        loop {
            match Self::read_vid(io, vid) {
                Ok(observed) if observed == (duty, uv) => return Ok(()),
                Err(IO_ERROR) => return Err(IO_ERROR),
                // The PWM trigger can remain set while a new duty is latching.
                _ => {}
            }
            if io.clock.monotonic_ns().wrapping_sub(start) >= DEADLINE_NS {
                let raw_period = io.register(gp107_voltage::VID_PERIOD_REGISTER).unwrap_or(u32::MAX);
                let raw_duty = io.register(gp107_voltage::VID_DUTY_REGISTER).unwrap_or(u32::MAX);
                io.note(0x4c47_0280, duty);
                io.note(0x4c47_0281, raw_period);
                io.note(0x4c47_0282, raw_duty);
                return Err(pmu_ls_start::TIMEOUT);
            }
            unsafe { nv_rs_os_schedule_tick() };
        }
    }

    fn set_vfe_active(
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
        enabled: bool,
    ) -> Result<(), NvStatus> {
        // _nv050799rm uses the legacy PERF VFE load RPC. The Falcon runs
        // 0x26e39 synchronously on enable to refresh the initial VF curve.
        let mut request = [0u8; 0x14];
        request[1] = 0x13;
        request[2] = 2;
        request[0x10] = u8::from(enabled);
        let result = transport.execute(io, &mut request);
        let observed = match result {
            Ok(status) | Err(status) => status,
        };
        io.note(if enabled { 0x4c47_0199 } else { 0x4c47_019c }, observed.0);
        let status = result?;
        if status == NvStatus::OK {
            Ok(())
        } else {
            Err(status)
        }
    }

    #[inline(never)]
    fn read_clock_curve(
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
        surface: &mut [u8],
    ) -> Result<(), NvStatus> {
        Self::read_clock_curve_ex(io, transport, surface, true)
    }

    fn read_clock_curve_ex(
        io: &mut PmuIo<'_, '_>, transport: &mut pmu_fbq::Transport, surface: &mut [u8],
        verbose: bool,
    ) -> Result<(), NvStatus> {
        use pmu_fbq::{Io, Queue};
        const OFFSET: u32 = 0x0b8c50;
        let count = u16::from_le_bytes([surface[4], surface[5]]);
        if count == 0 {
            return Err(INVALID_STATE);
        }
        io.surface_write(OFFSET, surface)?;
        // _nv012207rm selects copy-out for the separate class 05 status
        // surface. The request header carries the SET group's object mask.
        let mut request = pmu_volt::build_volt_boardobjgrp_set_rpc(5);
        request[1] = 0x0d;
        request[0x11] = 1;
        let status = transport.execute_with_scratch(io, Queue::Low, &mut request, 0x110)?;
        if verbose || status != NvStatus::OK {
            io.note(0x4c47_019a, status.0);
        }
        if status != NvStatus::OK {
            return Err(status);
        }
        io.surface_read(OFFSET, surface)?;
        for index in 0..usize::from(count) {
            gp107_clock_points::evaluated_point(surface, index)?;
        }
        if verbose {
            io.note(0x4c47_019b, u32::from(count));
            let first = gp107_clock_points::evaluated_point(surface, 0)?;
            io.note(0x4c47_019d, u32::from(first.frequency_mhz));
            io.note(0x4c47_019e, first.voltage_uv);
        }
        Ok(())
    }

    #[inline(never)]
    fn upload_group(
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
        unit: u8,
        class: u8,
        offset: u32,
        scratch: usize,
        group: &[u8],
        note: u32,
    ) -> Result<(), NvStatus> {
        use pmu_fbq::{Io, Queue};
        io.surface_write(offset, group)?;
        // All Pascal board-object units use the _nv012207rm envelope.
        let mut request = pmu_volt::build_volt_boardobjgrp_set_rpc(class);
        request[1] = unit;
        let status = transport.execute_with_scratch(io, Queue::Low, &mut request, scratch)?;
        io.note(note, status.0);
        if status == NvStatus::OK {
            Ok(())
        } else {
            Err(status)
        }
    }

    #[inline(never)]
    fn load_voltage(
        &self,
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
    ) -> Result<(), NvStatus> {
        let mut bytes = self.voltage.bytes();
        // GP107's _nv060941rm, _nv060968rm and _nv060945rm submit these
        // three group commands and their scratch sizes before VOLT_LOAD.
        for (index, (class, offset, size, scratch)) in [
            (0x13, 0x1e4b50, gp107_voltage::DEVICE_GROUP_BYTES, 0x40),
            (0x12, 0x1e5770, gp107_voltage::RAIL_GROUP_BYTES, 0x50),
            (0x14, 0x1e5360, gp107_voltage::POLICY_GROUP_BYTES, 0x20),
        ]
        .into_iter()
        .enumerate()
        {
            let (group, rest) = bytes.split_at(size);
            bytes = rest;
            Self::upload_group(
                io,
                transport,
                0x0e,
                class,
                offset,
                scratch,
                group,
                0x4c47_018b + index as u32,
            )?;
        }
        let mut load = pmu_volt::build_volt_load_rpc();
        let result = transport.execute(io, &mut load);
        let observed = match result {
            Ok(status) | Err(status) => status,
        };
        io.note(0x4c47_018e, observed.0);
        let status = result?;
        if status != NvStatus::OK {
            return Err(status);
        }
        let read = Self::read_logic_voltage(io, transport);
        io.note(
            0x4c47_018f,
            read.as_ref().err().map_or(0, |status| status.0),
        );
        let uv = read?;
        io.note(0x4c47_0190, uv);
        if uv == 0 {
            Err(INVALID_STATE)
        } else {
            Ok(())
        }
    }
}

pub(super) struct Session {
    framebuffer: Framebuffer,
    transport: pmu_fbq::Transport,
    gating: [u32; GATING_REGISTERS.len()],
    reset_on_stop: bool,
    fan_loaded: bool,
    pmgr: gp10x_boost3::PmgrOwnership,
}

pub(super) struct SessionStorage(ImageBuffer);

impl SessionStorage {
    #[inline(never)]
    pub(super) fn allocate(framebuffer: Framebuffer) -> Result<Self, i32> {
        let storage = ImageBuffer::allocate(core::mem::size_of::<Session>())?;
        let session = core::mem::ManuallyDrop::new(Session::new(framebuffer));
        unsafe {
            unsafe extern "C" {
                fn nv_rs_copy_owned(destination: *mut c_void, source: *const c_void, bytes: usize);
            }
            nv_rs_copy_owned(
                storage.ptr.as_ptr().cast(),
                (&*session as *const Session).cast(),
                core::mem::size_of::<Session>(),
            );
        }
        Ok(Self(storage))
    }

    pub(super) fn get(&mut self) -> &mut Session {
        unsafe { &mut *self.0.ptr.cast::<Session>().as_ptr() }
    }
}

impl Drop for SessionStorage {
    fn drop(&mut self) {
        unsafe { core::ptr::drop_in_place(self.get()) };
    }
}

impl Session {
    pub(super) fn new(framebuffer: Framebuffer) -> Self {
        Self {
            framebuffer,
            transport: pmu_fbq::Transport::for_gp107(),
            gating: [0; GATING_REGISTERS.len()],
            reset_on_stop: false,
            fan_loaded: false,
            pmgr: gp10x_boost3::PmgrOwnership::Unloaded,
        }
    }

    fn transport_unhealthy(&self) -> bool {
        self.transport.has_failed() || self.transport.has_unretired_reply()
    }

    #[inline(never)]
    pub(super) fn start(&mut self, aperture: &mut Aperture<'_>) -> Result<(), StartError> {
        let tables = prepare(aperture, self.framebuffer, &mut self.gating)?;
        let mut io = PmuIo {
            aperture,
            framebuffer: self.framebuffer,
            tables: tables.bytes(),
            saved_gating: self.gating,
            clock: LinuxClock,
        };
        let result = gp107_pmu_init::start(
            &mut io,
            &inputs(self.framebuffer),
            &mut self.transport,
            || unsafe { nv_rs_os_schedule_tick() },
        );
        let result = match &result {
            Ok(receipt) => {
                io.note(0x4c47_00d1, u32::from(receipt.falcon_value));
                io.register_acr_region(&mut self.transport)
                    .and_then(|()| io.bootstrap_sec2(&mut self.transport))
            }
            Err(error) => Err(*error),
        };
        match result {
            Ok(()) => Ok(()),
            Err(error) => {
                io.note(0x4c47_00d2, error.0);
                io.stop(&mut self.transport, false).map_err(|status| {
                    io.note(0x4c47_00d3, status.0);
                    StartError::Stop(errno(status))
                })?;
                self.transport.shut_down();
                Err(StartError::Init(errno(error)))
            }
        }
    }

    #[inline(never)]
    pub(super) fn start_runtime_clock(
        &mut self,
        aperture: &mut Aperture<'_>,
        board: &BoardGroups,
    ) -> Result<RuntimeClock, StartError> {
        let mut io = PmuIo {
            aperture,
            framebuffer: self.framebuffer,
            tables: &[],
            saved_gating: self.gating,
            clock: LinuxClock,
        };
        let baseline = read_clock_state(io.aperture.guard, board.is_gp102())
            .map_err(|status| StartError::Init(errno(status)))?;
        let mut vfe_touched = false;
        let result = self.configure_runtime_clock(&mut io, board, &mut vfe_touched);
        match result {
            Ok(clock) => Ok(clock),
            Err(error) => {
                // A policy the PMU did not release stays recorded; `stop` finishes the job.
                self.release_fan(&mut io);
                if self.pmgr.requires_falcon_reset() {
                    self.reset_on_stop = true;
                }
                let cleanup = if vfe_touched && !self.transport.has_failed() {
                    BoardGroups::set_vfe_active(&mut io, &mut self.transport, false)
                } else {
                    Ok(())
                };
                if self.transport_unhealthy() {
                    // The signed transaction checks the saved operating point
                    // after the Falcon is reset and before allowing fallback.
                    self.reset_on_stop = true;
                    io.note(0x4c47_01b5, error as u32);
                    return Err(StartError::Init(error));
                }
                let cleanup =
                    cleanup.and_then(|()| verify_clock_state(io.aperture.guard, &baseline));
                if let Err(status) = cleanup {
                    io.note(0x4c47_01b6, status.0);
                    // Reset the Falcon and let the outer transaction verify its
                    // original clock baseline before releasing the reservation.
                    self.reset_on_stop = true;
                }
                io.note(0x4c47_01b5, error as u32);
                Err(StartError::Init(error))
            }
        }
    }

    #[inline(never)]
    fn configure_runtime_clock(
        &mut self,
        io: &mut PmuIo<'_, '_>,
        board: &BoardGroups,
        vfe_touched: &mut bool,
    ) -> Result<RuntimeClock, i32> {
        let tables = board
            .load_tables(io, &mut self.transport, &mut self.fan_loaded)
            .map_err(errno)?;
        let mut status = ImageBuffer::allocate(gp107_clock_points::STATUS_BYTES)?;
        gp107_clock_points::serialize_status(tables.points, status.bytes_mut()).map_err(errno)?;
        *vfe_touched = true;
        BoardGroups::set_vfe_active(io, &mut self.transport, true).map_err(errno)?;
        self.apply_runtime_clock(io, board, &tables, status)
            .map_err(errno)
    }

    #[inline(never)]
    fn init_pmgr_power(
        &mut self,
        io: &mut PmuIo<'_, '_>,
        ina: gp10x_boost3::Ina3221Config,
    ) -> Result<(ImageBuffer, u32), NvStatus> {
        // Upload PMGR I2C_DEVICE (0x2a), PWR_DEVICE (0x27), PWR_CHANNEL (0x28), then PMGR_LOAD.
        // Required on GP102 because NV_PMGR_I2C2_PRIV_LEVEL_MASK (0xd7a8=0xcf) locks I2C port 2
        // writes to the signed LS PMU falcon.
        let mut i2c_buf = ImageBuffer::allocate(gp10x_boost3::PMGR_I2C_DEVICE_BYTES)
            .map_err(|_| NvStatus::INSUFFICIENT_RESOURCES)?;
        gp10x_boost3::serialize_pmgr_i2c_device_group(ina, i2c_buf.bytes_mut())?;
        BoardGroups::upload_group(
            io,
            &mut self.transport,
            gp10x_boost3::UNIT_PMGR,
            gp10x_boost3::PMGR_CLASS_I2C_DEVICE,
            gp10x_boost3::PMGR_I2C_DEVICE_OFFSET,
            gp10x_boost3::PMGR_I2C_DEVICE_SCRATCH,
            i2c_buf.bytes(),
            0x4c47_0270,
        )?;
        drop(i2c_buf);

        let mut pdev_buf = ImageBuffer::allocate(gp10x_boost3::PMGR_PWR_DEVICE_BYTES)
            .map_err(|_| NvStatus::INSUFFICIENT_RESOURCES)?;
        gp10x_boost3::serialize_pmgr_pwr_device_group(ina, pdev_buf.bytes_mut())?;
        BoardGroups::upload_group(
            io,
            &mut self.transport,
            gp10x_boost3::UNIT_PMGR,
            gp10x_boost3::PMGR_CLASS_PWR_DEVICE,
            gp10x_boost3::PMGR_PWR_DEVICE_OFFSET,
            gp10x_boost3::PMGR_PWR_DEVICE_SCRATCH,
            pdev_buf.bytes(),
            0x4c47_0271,
        )?;
        drop(pdev_buf);

        let mut pch_buf = ImageBuffer::allocate(gp10x_boost3::PMGR_PWR_CHANNEL_BYTES)
            .map_err(|_| NvStatus::INSUFFICIENT_RESOURCES)?;
        gp10x_boost3::serialize_pmgr_pwr_channel_group(ina, pch_buf.bytes_mut())?;
        BoardGroups::upload_group(
            io,
            &mut self.transport,
            gp10x_boost3::UNIT_PMGR,
            gp10x_boost3::PMGR_CLASS_PWR_CHANNEL,
            gp10x_boost3::PMGR_PWR_CHANNEL_OFFSET,
            gp10x_boost3::PMGR_PWR_CHANNEL_SCRATCH,
            pch_buf.bytes(),
            0x4c47_0272,
        )?;
        drop(pch_buf);

        // Before PMGR_LOAD: nothing that can fail without a PMU reply may sit between the
        // load and the code that unloads again.
        let mut status_buf = ImageBuffer::allocate(gp10x_boost3::PMGR_PWR_CHANNEL_STATUS_BYTES)
            .map_err(|_| NvStatus::INSUFFICIENT_RESOURCES)?;
        let mut load = gp10x_boost3::build_pmgr_load_rpc();
        let load_res = self.transport.execute(io, &mut load);
        if let Ok(status) = load_res {
            io.note(0x4c47_0273, status.0);
        }
        let published = self.transport.last_execute_published();
        let unhealthy = self.transport_unhealthy();
        self.pmgr.record_load(load_res, published, unhealthy)?;

        let queried = Self::query_pmgr_power_mw(
            io,
            &mut self.transport,
            ina,
            &mut status_buf,
            false,
            None,
        );
        if let Ok(Some(mw)) = queried {
            return Ok((status_buf, mw));
        }
        let sample_err = queried.err().unwrap_or(INVALID_STATE);
        let unload_res = self.release_pmgr(io);
        Err(unload_res.err().unwrap_or(sample_err))
    }

    /// Asks the PMU to release an active `PMGR` instance (and its INA3221 polling). Only an
    /// acknowledged `PMGR_UNLOAD` clears `pmgr`. A rejected unload, or a transport that cannot
    /// carry one, keeps ownership recorded and sets `reset_on_stop` so `stop()` resets the
    /// Falcon instead of detaching from a PMU that may still run PMGR.
    fn release_pmgr(&mut self, io: &mut PmuIo<'_, '_>) -> Result<(), NvStatus> {
        if !self.pmgr.is_owned() {
            return Ok(());
        }
        let attempt = if self.transport.has_failed() {
            Err(INVALID_STATE)
        } else {
            Self::unload_pmgr_power(io, &mut self.transport)
        };
        let result = self.pmgr.record_unload(attempt);
        if result.is_err() {
            self.reset_on_stop = true;
        }
        result
    }

    #[inline(never)]
    fn unload_pmgr_power(
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
    ) -> Result<(), NvStatus> {
        let mut unload = gp10x_boost3::build_pmgr_unload_rpc();
        let status = transport.execute(io, &mut unload)?;
        io.note(0x4c47_0275, status.0);
        if status == NvStatus::OK { Ok(()) } else { Err(status) }
    }

    #[inline(never)]
    fn query_pmgr_power_mw(
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
        ina: gp10x_boost3::Ina3221Config,
        status_buf: &mut ImageBuffer,
        allow_inject: bool,
        inject_56_out: Option<&mut bool>,
    ) -> Result<Option<u32>, NvStatus> {
        use pmu_fbq::{Io, Queue};
        if allow_inject {
            let mode = gp10x_boost3::Boost3InjectFault::from_param(unsafe {
                nv_rs_gp10x_boost3_inject_fault()
            });
            match mode {
                gp10x_boost3::Boost3InjectFault::PowerRpcOnce if consume_inject_fault(mode) => {
                    io.note(0x4c47_0274, pmu_fbq::GENERIC.0);
                    io.note(0x4c47_0276, 0xfe);
                    return Err(pmu_fbq::GENERIC);
                }
                gp10x_boost3::Boost3InjectFault::PowerRpcRepeat => {
                    io.note(0x4c47_0274, pmu_fbq::GENERIC.0);
                    io.note(0x4c47_0276, 0xfd);
                    return Err(pmu_fbq::GENERIC);
                }
                gp10x_boost3::Boost3InjectFault::PowerImplausible => {
                    return Ok(None);
                }
                gp10x_boost3::Boost3InjectFault::PowerRpcAndTransitionNotSupportedOnce
                    if consume_inject_fault(mode) =>
                {
                    if let Some(flag) = inject_56_out {
                        *flag = true;
                    }
                    io.note(0x4c47_0274, pmu_fbq::GENERIC.0);
                    io.note(0x4c47_0276, 0xfc);
                    return Err(pmu_fbq::GENERIC);
                }
                _ => {}
            }
        }
        gp10x_boost3::init_pmgr_channel_status_request(ina, status_buf.bytes_mut())?;
        io.surface_write(gp10x_boost3::PMGR_PWR_CHANNEL_STATUS_OFFSET, status_buf.bytes())?;
        let mut request = pmu_volt::build_volt_boardobjgrp_set_rpc(gp10x_boost3::PMGR_CLASS_PWR_CHANNEL);
        request[1] = gp10x_boost3::UNIT_PMGR;
        request[0x11] = 1; // GET_STATUS (copy-out)
        let status = transport.execute_with_scratch(
            io,
            Queue::Low,
            &mut request,
            gp10x_boost3::PMGR_PWR_CHANNEL_STATUS_SCRATCH,
        )?;
        if status != NvStatus::OK {
            io.note(0x4c47_0274, status.0);
            io.note(
                0x4c47_0276,
                u32::from(request[5]) | (u32::from(request[4]) << 8),
            );
            return Err(status);
        }
        io.surface_read(gp10x_boost3::PMGR_PWR_CHANNEL_STATUS_OFFSET, status_buf.bytes_mut())?;
        Ok(gp10x_boost3::parse_pmgr_channel_status_mw(ina, status_buf.bytes()))
    }

    #[inline(never)]
    fn try_init_boost3(
        &mut self,
        io: &mut PmuIo<'_, '_>,
        tables: &ClockTables<'_>,
        status: ImageBuffer,
        rated_peak: OperatingPoint,
    ) -> Result<Option<(Boost3Box, Boost3FirstSample)>, NvStatus> {
        if gp10x_boost3::Boost3Mode::from_param(unsafe { nv_rs_gp10x_boost3() })
            != gp10x_boost3::Boost3Mode::Enable
        {
            return Ok(None);
        }
        let boot0 = io.register(0x0000_0000)?;
        let pci_id = io.register(gp10x_mclk_p0::PCI_CONFIG_MIRROR)?;
        let cfg = match gp10x_boost3::Boost3VbiosConfig::from_rom(tables.rom, boot0, pci_id) {
            Ok(cfg) => cfg,
            Err(reason) => {
                io.note(0x4c47_0260, reason as u32);
                let detail = if reason == gp10x_boost3::Boost3Refusal::PowerPolicyTable {
                    gp10x_boost3::power_policy_fault(tables.rom).map_or([0; 4], |f| f.words())
                } else {
                    [0; 4]
                };
                unsafe {
                    nv_rs_gp10x_boost3_off_log(
                        io.aperture.guard.pci_token(),
                        reason as u32,
                        detail.as_ptr(),
                    );
                }
                return Ok(None);
            }
        };
        let (pmgr_status, idle_power_mw) = match self.init_pmgr_power(io, cfg.ina3221) {
            Ok(pair) => pair,
            Err(err) => {
                io.note(0x4c47_0260, gp10x_boost3::Boost3Refusal::Ina3221LiveProbe as u32);
                let detail = [err.0, 0, 0, 0];
                unsafe {
                    nv_rs_gp10x_boost3_off_log(
                        io.aperture.guard.pci_token(),
                        gp10x_boost3::Boost3Refusal::Ina3221LiveProbe as u32,
                        detail.as_ptr(),
                    );
                }
                self.pmgr
                    .resolve_setup_fallback(self.transport_unhealthy(), err)?;
                return Ok(None);
            }
        };
        io.note(0x4c47_0261, idle_power_mw);
        // PMGR is owned from here on: every exit without a Boost3Box releases it or fails setup.
        let ready = Self::init_boost3_with_pmgr(
            io,
            &mut self.transport,
            tables,
            status,
            rated_peak,
            cfg,
            pmgr_status,
            idle_power_mw,
        );
        match ready {
            Ok(Some(pair)) => Ok(Some(pair)),
            Ok(None) => {
                let unload_err = self.release_pmgr(io).err().unwrap_or(INVALID_STATE);
                self.pmgr
                    .resolve_setup_fallback(self.transport_unhealthy(), unload_err)?;
                Ok(None)
            }
            Err(err) => {
                let _ = self.release_pmgr(io);
                Err(err)
            }
        }
    }

    #[inline(never)]
    #[allow(clippy::too_many_arguments)]
    fn init_boost3_with_pmgr(
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
        tables: &ClockTables<'_>,
        status: ImageBuffer,
        rated_peak: OperatingPoint,
        cfg: gp10x_boost3::Boost3VbiosConfig,
        pmgr_status: ImageBuffer,
        idle_power_mw: u32,
    ) -> Result<Option<(Boost3Box, Boost3FirstSample)>, NvStatus> {
        let mut vfe_set_buf = ImageBuffer::allocate(gp10x_boost3::VFE_MONITOR_SET_BYTES)
            .map_err(|_| NvStatus::INSUFFICIENT_RESOURCES)?;
        let set_arr: &mut [u8; gp10x_boost3::VFE_MONITOR_SET_BYTES] =
            vfe_set_buf.bytes_mut().try_into().map_err(|_| INVALID_STATE)?;
        gp10x_boost3::init_vfe_monitor_set_rpc(set_arr, cfg.rel_vfe_idx);
        let set_status = transport.execute(io, set_arr)?;
        if set_status != NvStatus::OK {
            io.note(0x4c47_0260, gp10x_boost3::Boost3Refusal::PmuVfeMonitor as u32);
            boost3_off_log(io, gp10x_boost3::Boost3Refusal::PmuVfeMonitor);
            return if transport.has_failed() { Err(set_status) } else { Ok(None) };
        }
        drop(vfe_set_buf);

        let mut vfe_get_buf = ImageBuffer::allocate(gp10x_boost3::VFE_MONITOR_GET_BYTES)
            .map_err(|_| NvStatus::INSUFFICIENT_RESOURCES)?;
        let vrel_uv = match Self::query_vfe_vrel_uv(io, transport, &mut vfe_get_buf) {
            Ok(Some(uv)) => uv,
            Ok(None) => {
                io.note(0x4c47_0260, gp10x_boost3::Boost3Refusal::PmuVfeMonitor as u32);
                boost3_off_log(io, gp10x_boost3::Boost3Refusal::PmuVfeMonitor);
                return Ok(None);
            }
            Err(err) => {
                io.note(0x4c47_0260, gp10x_boost3::Boost3Refusal::PmuVfeMonitor as u32);
                boost3_off_log(io, gp10x_boost3::Boost3Refusal::PmuVfeMonitor);
                return if transport.has_failed() { Err(err) } else { Ok(None) };
            }
        };
        io.note(0x4c47_0262, vrel_uv);

        let ladder_buf =
            ImageBuffer::allocate(core::mem::size_of::<gp10x_boost3::Boost3Ladder>())
                .map_err(|_| NvStatus::INSUFFICIENT_RESOURCES)?;
        let ladder =
            unsafe { &mut *ladder_buf.ptr.as_ptr().cast::<gp10x_boost3::Boost3Ladder>() };
        let count = match ladder.populate_from_curve(
            tables.rom,
            tables.fll,
            status.bytes(),
            rated_peak,
            cfg.factory_delta_khz,
            vrel_uv,
        ) {
            Ok(n) if n > ladder.rated_idx() + 1 => n,
            _ => {
                io.note(0x4c47_0260, gp10x_boost3::Boost3Refusal::LadderBuild as u32);
                boost3_off_log(io, gp10x_boost3::Boost3Refusal::LadderBuild);
                return Ok(None);
            }
        };
        io.note(0x4c47_0263, count as u32);
        if let Some(top) = ladder.get(count - 1) {
            io.note(0x4c47_0264, top.clocks.gpc_khz);
            io.note(0x4c47_0265, top.rail.target_uv);
        }
        let pci = io.aperture.guard.pci_token();
        let stored_pl = crate::rmapi_node::gp10x_stored_power_limit_mw(pci);
        let init_power_cap_mw = match gp10x_boost3::resolve_power_limit_mw(
            cfg.min_power_mw,
            cfg.rated_power_mw,
            cfg.max_power_mw,
            stored_pl,
        ) {
            Ok(mw) => mw,
            Err(bad_mw) => {
                io.note(0x4c47_0277, bad_mw);
                unsafe {
                    nv_rs_gp10x_boost3_power_invalid_log(
                        pci,
                        bad_mw,
                        cfg.min_power_mw,
                        cfg.max_power_mw,
                        cfg.rated_power_mw,
                    );
                }
                cfg.rated_power_mw
            }
        };
        let mut b3_box = Boost3Box::new(
            cfg,
            vrel_uv,
            rated_peak,
            ladder_buf,
            status,
            vfe_get_buf,
            pmgr_status,
            io.clock.monotonic_ns(),
            rated_peak.clocks.gpc_khz,
        )?;
        let _ = b3_box.effective_thermal_target_c(io);
        let _ = b3_box.effective_voltage_cap_uv(io);
        let first_sample = Boost3FirstSample {
            power_mw: idle_power_mw,
            power_cap_mw: init_power_cap_mw,
        };
        Ok(Some((b3_box, first_sample)))
    }

    #[inline(never)]
    fn query_vfe_vrel_uv(
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
        vfe_get_buf: &mut ImageBuffer,
    ) -> Result<Option<u32>, NvStatus> {
        let get_arr: &mut [u8; gp10x_boost3::VFE_MONITOR_GET_BYTES] =
            vfe_get_buf.bytes_mut().try_into().map_err(|_| INVALID_STATE)?;
        gp10x_boost3::init_vfe_monitor_get_rpc(get_arr);
        let status = transport.execute(io, get_arr)?;
        if status != NvStatus::OK {
            return Err(status);
        }
        Ok(gp10x_boost3::parse_vfe_monitor_get_uv(get_arr))
    }

    #[inline(never)]
    fn apply_runtime_clock(
        &mut self,
        io: &mut PmuIo<'_, '_>,
        board: &BoardGroups,
        tables: &ClockTables<'_>,
        mut status: ImageBuffer,
    ) -> Result<RuntimeClock, NvStatus> {
        BoardGroups::read_clock_curve(io, &mut self.transport, status.bytes_mut())?;
        let point = BoardGroups::note_operating_point(io, tables.rom, tables.fll, status.bytes())?;
        let vid = gp107_voltage::ThermalVid::from_groups(board.voltage.bytes())?;
        vid.expected_duty(point.rail.target_uv)?;
        let (duty, initial_uv) = BoardGroups::read_vid(io, &vid)?;
        let initial = BoardGroups::read_fll_requests(io, tables.fll, board.gp102)?;
        // GP102 boots in P8 at 0.700 V below the P0 MCLK/video VFE floor (observed on GP102 only).
        if initial_uv != BoardGroups::read_logic_voltage(io, &mut self.transport)?
            || (!board.is_gp102() && initial_uv < point.rail.minimum_uv)
            || initial_uv >= point.rail.target_uv
            || initial.gpc_khz >= point.clocks.gpc_khz
            || initial.xbar_khz > point.clocks.xbar_khz
            || initial.sys_khz > point.clocks.sys_khz
        {
            return Err(INVALID_STATE);
        }
        let baseline = OperatingPoint {
            clocks: initial,
            rail: LogicRail {
                target_uv: initial_uv,
                minimum_uv: initial_uv,
            },
        };
        if vid.expected_duty(initial_uv)? != duty {
            return Err(INVALID_STATE);
        }
        let (vid_period, vid_base_uv, vid_scale_uv) = vid.calibration();
        let levels = gp107_clock_pstate::ClockPstates::from_rom(tables.rom)?;
        let thermal_hard_latched = board.gp102 && io.aperture.guard.gp10x_thermal_hard_latched();
        let (boost3, first_sample) = if board.gp102 {
            self.try_init_boost3(io, tables, status, point)?.unzip()
        } else {
            (None, None)
        };
        let clock = RuntimeClock::allocate(
            tables.fll,
            tables.rom,
            vid,
            baseline,
            point,
            levels.highest_target(),
            board.gp102,
            thermal_hard_latched,
            boost3,
        );
        let mut clock = clock;
        if clock.is_err() {
            // The Boost3 state went down with the failed allocation; release PMGR if owned.
            let _ = self.release_pmgr(io);
        }
        if let (true, Ok(clock)) = (board.gp102, clock.as_mut()) {
            if unsafe { nv_rs_gp10x_idle_p8() } != 0 {
                let pci = io.aperture.guard.pci_token();
                let plan = gp10x_idle::idle_plan_from_tables(&levels, tables.fll, initial);
                let hardware = &mut clock.data().hardware;
                hardware.idle = gp10x_idle::IdleFloor::new(plan.point.ok());
                hardware.idle_minimums = plan.minimums;
                let (event, status) = match plan.point {
                    Ok(_) => (IDLE_LOG_ARMED, unsafe { nv_rs_idle_pstate_delay_s() }),
                    Err(refusal) => (IDLE_LOG_REFUSED, refusal as u32),
                };
                hardware.log_idle(pci, event, status);
            }
        }
        if board.gp102 {
            let pci = io.aperture.guard.pci_token();
            if clock.is_ok() {
                crate::rmapi_node::gp10x_publish_vid_calibration(pci, vid_period, vid_base_uv, vid_scale_uv);
                // Only now does a runtime clock own the sample and clear it when it stops.
                if let Some(sample) = first_sample {
                    crate::rmapi_node::gp10x_publish_power_volt(
                        pci,
                        Some(initial_uv),
                        sample.power_mw,
                        sample.power_cap_mw,
                        None,
                    );
                }
            } else {
                crate::rmapi_node::gp10x_clear_vid_calibration(pci);
            }
        }
        clock
    }

    #[inline(never)]
    pub(super) fn stop_runtime_clock(
        &mut self,
        aperture: &mut Aperture<'_>,
        clock: &mut RuntimeClock,
    ) -> Result<(), i32> {
        let mut io = PmuIo {
            aperture,
            framebuffer: self.framebuffer,
            tables: &[],
            saved_gating: self.gating,
            clock: LinuxClock,
        };
        if !clock.data().hardware.gp102 {
            let hardware = &mut clock.data().hardware;
            if let Err(status) = hardware.restore_with_retries(&mut io, &mut self.transport) {
                if !self.transport.has_failed() && !self.transport.has_unretired_reply() {
                    return Err(errno(status));
                }
                // A lost reply may follow a completed transition. Confirm the
                // FLL requests and regulator without issuing another PMU command.
                hardware.verify_baseline_readback(&mut io).map_err(errno)?;
                self.reset_on_stop = true;
                return Ok(());
            }
            if BoardGroups::set_vfe_active(&mut io, &mut self.transport, false).is_err() {
                // The clock and regulator rollback succeeded. Disable VFE by
                // resetting the Falcon if firmware rejects or loses the request.
                self.reset_on_stop = true;
            }
            return Ok(());
        }
        let hardware = &mut clock.data().hardware;
        let latched_before = hardware.mclk_restore_failed;
        let _ = hardware.leave_idle(&mut io, &mut self.transport);
        let restored = hardware.restore(&mut io, &mut self.transport);
        let pci = io.aperture.guard.pci_token();
        hardware.report_new_mclk_latch(pci, latched_before);
        crate::rmapi_node::gp10x_publish_power_volt(pci, Some(0), 0, 0, None);
        crate::rmapi_node::gp10x_clear_vid_calibration(pci);
        let _ = self.release_pmgr(&mut io);
        let restored = if hardware.mclk_restore_failed {
            // Nothing after this lowers the rail: without a last resort the next owner of
            // the GPU inherits boost voltage and possibly DRAM at P0.
            let outcome = hardware
                .teardown_last_resort(&mut io, &mut self.transport, latched_before);
            io.note(0x4c47_01f0, outcome.note());
            if outcome != gp10x_mclk_p0::TeardownOutcome::Restored {
                // DRAM is not shown at P8: leave VFE running with the clocks and the rail.
                return restored.and(Err(INVALID_STATE)).map_err(errno);
            }
            Ok(())
        } else {
            restored
        };
        let mut ctx = (&mut io, &mut self.transport, &*hardware);
        let stop = gp10x_mclk_p0::finish_gp102_teardown(
            &mut ctx,
            restored,
            |(_, transport, _)| gp10x_mclk_p0::TransportStatus {
                failed: transport.has_failed(),
                unretired_reply: transport.has_unretired_reply(),
            },
            |(io, transport, _)| BoardGroups::set_vfe_active(io, transport, false),
            |(io, _, hardware)| hardware.verify_baseline_readback(io),
        )
        .map_err(errno)?;
        if stop == gp10x_mclk_p0::TeardownStop::ResetOnStop {
            self.reset_on_stop = true;
        }
        Ok(())
    }

    pub(super) fn failed_at_default_clocks(&self, clock: &mut RuntimeClock) -> bool {
        let hardware = &clock.data().hardware;
        gp10x_mclk_p0::failed_at_default_clocks(gp10x_mclk_p0::DefaultClockState {
            transport_failed: self.transport.has_failed(),
            clock_changed: hardware.clock_changed,
            voltage_changed: hardware.voltage_changed,
            mclk_p0_active: hardware.mclk_p0_active,
            mclk_restore_failed: hardware.mclk_restore_failed,
        })
    }

    /// Returns true when a pending core clock/rail rollback cannot be retried
    /// (poisoned PMU queue or exhausted rollback retries). A latched MCLK failure
    /// alone does not retire the runtime; a latch that coincides with a poisoned
    /// PMU queue (or exhausted rollback retries) and a pending rollback is retired
    /// by the worker like any other unrecoverable rollback.
    pub(super) fn rollback_requires_retirement(&self, clock: &mut RuntimeClock) -> bool {
        let hardware = &clock.data().hardware;
        (hardware.has_pending_rollback() && !hardware.can_retry_rollback(&self.transport))
            // A thermal trip the tick could not act on: only teardown may still lower anything.
            || hardware.thermal_guard.retirement_requested()
            // A Boost 3.0 step-down to rated that could not be confirmed, likewise.
            || hardware.boost3.as_ref().is_some_and(|b3| b3.retire_requested)
    }

    #[inline(never)]
    pub(super) fn service_runtime_clock(
        &mut self,
        aperture: &mut Aperture<'_>,
        clock: &mut RuntimeClock,
        request: Option<[u32; 5]>,
    ) -> Result<(), NvStatus> {
        let latched_before = clock.data().hardware.mclk_restore_failed;
        let result = self.service_runtime_clock_inner(aperture, clock, request);
        clock.data().hardware.report_new_mclk_latch(aperture.guard.pci_token(), latched_before);
        result
    }

    #[inline(never)]
    fn service_runtime_clock_inner(
        &mut self,
        aperture: &mut Aperture<'_>,
        clock: &mut RuntimeClock,
        request: Option<[u32; 5]>,
    ) -> Result<(), NvStatus> {
        let clock = clock.data();
        let mut io = PmuIo {
            aperture,
            framebuffer: self.framebuffer,
            tables: &[],
            saved_gating: self.gating,
            clock: LinuxClock,
        };
        // Before the latch return below: a latched MCLK failure idles every transition, but
        // the temperature guard has to keep sampling through it.
        if clock.hardware.gp102 { clock.hardware.service_thermal_guard(&mut io, &mut self.transport); }
        if request.is_none() && clock.hardware.gp102 && clock.hardware.mclk_restore_failed { return Ok(()); }
        if request.is_none() && clock.hardware.has_pending_rollback() {
            return clock.hardware.retry_rollback(&mut io, &mut self.transport);
        }
        let mut policy = RuntimeClockPolicy {
            io: &mut io,
            transport: &mut self.transport,
            hardware: &mut clock.hardware,
        };
        if let Some([client, handle, flags, duration, destroy]) = request {
            if policy.hardware.gp102 && (destroy != 0 || flags == gp107_boost::CLEAR_CUDA)
                && unsafe { nv_rs_gp10x_mclk_p0() } != 0
            {
                policy.io.note(0x4c47_0201, destroy);
                policy.io.note(0x4c47_0202, client);
                policy.io.note(0x4c47_0203, handle);
                policy.io.note(0x4c47_0204, flags);
            }
            let existing = clock.owners.iter().position(|slot| {
                slot.as_ref()
                    .is_some_and(|owner| owner.client == client && owner.handle == handle)
            });
            let index = match existing {
                Some(index) => index,
                None if (flags, duration)
                    == (gp107_boost::ACQUIRE_CUDA, gp107_boost::PERMANENT) =>
                {
                    let owner = Some(BoostOwner {
                        client,
                        handle,
                        state: gp107_boost::Owner::default(),
                    });
                    if let Some(index) = clock.owners.iter().position(Option::is_none) {
                        clock.owners.as_mut_slice()[index] = owner;
                        index
                    } else {
                        clock
                            .owners
                            .push(owner)
                            .ok_or(NvStatus::INSUFFICIENT_RESOURCES)?
                    }
                }
                None => {
                    return clock.boost.control(
                        &mut gp107_boost::Owner::default(),
                        &mut policy,
                        flags,
                        duration,
                    );
                }
            };
            let slot = &mut clock.owners.as_mut_slice()[index];
            let owner = &mut slot.as_mut().ok_or(INVALID_STATE)?.state;
            let result = clock.boost.control(owner, &mut policy, flags, duration);
            if owner.is_empty() {
                *slot = None;
            }
            result
        } else {
            policy.hardware.service_boost3(policy.io, policy.transport);
            let fast_tick = policy.hardware.boost3_fast_tick();
            let now = if policy.hardware.gp102 { policy.io.clock.monotonic_ns() } else { 0 };
            let run_boost_tick = if !fast_tick {
                policy.hardware.boost_tick_last_ns = now;
                true
            } else if policy.hardware.boost_tick_last_ns == 0
                || now.wrapping_sub(policy.hardware.boost_tick_last_ns) >= 950_000_000
            {
                policy.hardware.boost_tick_last_ns = now;
                true
            } else {
                false
            };
            let tick_res = if run_boost_tick {
                clock.boost.tick(&mut policy).map(|_| ())
            } else {
                Ok(())
            };
            let all_idle = clock.owners.iter().all(|slot| slot.is_none())
                && !clock.hardware.raised
                && !clock.hardware.clock_changed
                && !clock.hardware.voltage_changed;
            if clock.hardware.gp102 && all_idle {
                let mclk_gen = unsafe { nv_rs_gp10x_mclk_p0_gen() };
                let mclk_pending = clock.hardware.mclk_gen.is_pending(mclk_gen);
                if !mclk_pending {
                    let quiet = tick_res.is_ok() && !self.transport.has_failed();
                    clock.hardware.service_idle(&mut io, &mut self.transport, quiet);
                }
                if mclk_pending && clock.hardware.leave_idle(&mut io, &mut self.transport).is_ok() {
                    let mode = unsafe { nv_rs_gp10x_mclk_p0() };
                    let result = clock.hardware.service_mclk_p0(&mut io, &mut self.transport, mode);
                    let _ = clock.hardware.mclk_gen.record_attempt(
                        mclk_gen,
                        gp10x_mclk_p0::MclkGenAttempt {
                            result,
                            touched: clock.hardware.mclk_touched,
                            mclk_restore_failed: clock.hardware.mclk_restore_failed,
                            transport_failed: self.transport.has_failed(),
                        },
                    );
                }
            }
            tick_res
        }
    }

    #[inline(never)]
    pub(super) fn start_graphics(&mut self, aperture: &mut Aperture<'_>) -> Result<(), i32> {
        if !self.transport.region_sent() {
            return Err(-5);
        }
        let mut io = PmuIo {
            aperture,
            framebuffer: self.framebuffer,
            tables: &[],
            saved_gating: self.gating,
            clock: LinuxClock,
        };
        for (index, falcon) in [pmu_fbq::FALCON_FECS, pmu_fbq::FALCON_GPCCS]
            .into_iter()
            .enumerate()
        {
            let mut request = pmu_fbq::bootstrap_request(falcon, true);
            let status = self
                .transport
                .execute(&mut io, &mut request)
                .map_err(errno)?;
            io.note(0x4c47_0189 + index as u32, status.0);
            if status != NvStatus::OK {
                return Err(errno(status));
            }
        }
        Ok(())
    }

    /// Asks the PMU to release an uploaded fan policy. Only an acknowledged unload clears
    /// `fan_loaded` (and, in `unload_fan`, the hwmon summary). A rejected unload, or a
    /// transport that cannot carry one, is recorded (note 0x4c470233) and makes the stop
    /// reset the Falcon instead of detaching from a PMU that may still run the policy.
    fn release_fan(&mut self, io: &mut PmuIo<'_, '_>) {
        let mut accounting = gp10x_fan::FanLoadAccounting {
            fan_loaded: self.fan_loaded,
            reset_on_stop: self.reset_on_stop,
        };
        if !accounting.fan_loaded {
            return;
        }
        let released = if self.transport.has_failed() {
            Err(INVALID_STATE)
        } else {
            BoardGroups::unload_fan(io, &mut self.transport)
        };
        if let Err(status) = accounting.after_release(released) {
            io.note(0x4c47_0233, status.0);
        }
        self.fan_loaded = accounting.fan_loaded;
        self.reset_on_stop = accounting.reset_on_stop;
    }

    #[inline(never)]
    pub(super) fn stop(&mut self, aperture: &mut Aperture<'_>) -> Result<(), i32> {
        let mut io = PmuIo {
            aperture,
            framebuffer: self.framebuffer,
            tables: &[],
            saved_gating: self.gating,
            clock: LinuxClock,
        };
        let was_fan_loaded = self.fan_loaded;
        if was_fan_loaded {
            BoardGroups::note_fan_pwm(&mut io, 0x4c47_0225, 0x4c47_0226);
            self.release_fan(&mut io);
            BoardGroups::note_fan_pwm(&mut io, 0x4c47_022b, 0x4c47_022c);
        }
        let _ = self.release_pmgr(&mut io);
        // On failure the session is kept and a retried stop finds `fan_loaded` / `pmgr`
        // still set for anything that was never released, and tries the unload again.
        let reset = self.reset_on_stop || self.pmgr.requires_falcon_reset();
        io.stop(&mut self.transport, reset).map_err(|status| {
            io.note(0x4c47_00d3, status.0);
            errno(status)
        })?;
        if self.fan_loaded {
            // The unload was not acknowledged, but the PMU that ran the policy is now reset.
            crate::rmapi_node::gp10x_publish_fan_curve(io.aperture.guard.pci_token(), None);
            self.fan_loaded = false;
        }
        self.pmgr.record_stop_completed(reset);
        if was_fan_loaded {
            BoardGroups::note_fan_pwm(&mut io, 0x4c47_0231, 0x4c47_0232);
        }
        self.transport.shut_down();
        Ok(())
    }
}

impl RuntimeClock {
    pub(super) fn destroy(&mut self, client: u32, handle: u32, pci: *mut c_void) -> Result<(), NvStatus> {
        let clock = self.data();
        if clock.hardware.gp102 && unsafe { nv_rs_gp10x_mclk_p0() } != 0 {
            unsafe {
                nv_rs_bringup_note(pci, 0x4c47_0201, 1);
                nv_rs_bringup_note(pci, 0x4c47_0202, client);
                nv_rs_bringup_note(pci, 0x4c47_0203, handle);
                nv_rs_bringup_note(pci, 0x4c47_0204, 0);
            }
        }

        let existing = clock.owners.iter().position(|slot| {
            slot.as_ref()
                .is_some_and(|owner| owner.client == client && owner.handle == handle)
        });
        if let Some(index) = existing {
            let slot = &mut clock.owners.as_mut_slice()[index];
            clock
                .boost
                .destroy(&mut slot.as_mut().ok_or(INVALID_STATE)?.state)?;
            *slot = None;
        }
        Ok(())
    }

    pub(super) fn has_pending_rollback(&mut self) -> bool {
        self.data().hardware.has_pending_rollback()
    }

    #[inline(never)]
    fn allocate(
        fll: &[u8],
        rom: &[u8],
        vid: gp107_voltage::ThermalVid,
        baseline: OperatingPoint,
        peak: OperatingPoint,
        highest_target: u32,
        gp102: bool,
        thermal_hard_latched: bool,
        boost3: Option<Boost3Box>,
    ) -> Result<Self, NvStatus> {
        let allocation =
            |bytes| ImageBuffer::allocate(bytes).map_err(|_| NvStatus::INSUFFICIENT_RESOURCES);
        let packet = allocation(gp107_clock_transition::REQUEST_BYTES)?;
        let seq_buf = if gp102 { Some(allocation(gp10x_mclk_p0::SEQ_MAX_BYTES)?) } else { None };
        let mut fll_group = allocation(fll.len())?;
        for (byte, source) in fll_group.bytes_mut().iter_mut().zip(fll) {
            *byte = core::hint::black_box(*source);
        }
        let rom_image = if boost3.is_some() {
            let mut image = allocation(rom.len())?;
            nv_rs_core::le::idx::copy(image.bytes_mut(), rom);
            Some(image)
        } else { None };
        let storage = allocation(core::mem::size_of::<RuntimeClockData>())?;
        let data = storage.ptr.as_ptr().cast::<RuntimeClockData>();
        // The zeroed kernel allocation provides the alignment of all fields.
        // Initialize in place to avoid copying the aggregate in kernel code.
        unsafe {
            let hardware = core::ptr::addr_of_mut!((*data).hardware);
            core::ptr::addr_of_mut!((*hardware).gp102).write(gp102);
            core::ptr::addr_of_mut!((*hardware).fll).write(fll_group);
            core::ptr::addr_of_mut!((*hardware).rom).write(rom_image);
            core::ptr::addr_of_mut!((*hardware).vid).write(vid);
            core::ptr::addr_of_mut!((*hardware).baseline).write(baseline);
            core::ptr::addr_of_mut!((*hardware).peak).write(peak);
            core::ptr::addr_of_mut!((*hardware).current).write(baseline);
            core::ptr::addr_of_mut!((*hardware).highest_target).write(highest_target);
            core::ptr::addr_of_mut!((*hardware).voltage_changed).write(false);
            core::ptr::addr_of_mut!((*hardware).clock_changed).write(false);
            core::ptr::addr_of_mut!((*hardware).raised).write(false);
            core::ptr::addr_of_mut!((*hardware).fll_restore_accepted).write(false);
            core::ptr::addr_of_mut!((*hardware).voltage_restore_accepted).write(false);
            core::ptr::addr_of_mut!((*hardware).rollback_retries).write(0);
            core::ptr::addr_of_mut!((*hardware).packet).write(packet);
            core::ptr::addr_of_mut!((*hardware).seq_buf).write(seq_buf);
            core::ptr::addr_of_mut!((*hardware).mclk_gen).write(if gp102 {
                // Generation before mode: the setter stores mode, smp_wmb, then bumps gen.
                gp10x_mclk_p0::sample_initial_mclk_gen(
                    || unsafe { nv_rs_gp10x_mclk_p0_gen() },
                    || unsafe { nv_rs_gp10x_mclk_p0() },
                )
            } else {
                gp10x_mclk_p0::MclkGenState::new(0, 0)
            });
            core::ptr::addr_of_mut!((*hardware).mclk_init_done).write(false);
            core::ptr::addr_of_mut!((*hardware).mclk_p0_active).write(false);
            core::ptr::addr_of_mut!((*hardware).mclk_restore_failed).write(false);
            core::ptr::addr_of_mut!((*hardware).mclk_active_subp0).write(0);
            core::ptr::addr_of_mut!((*hardware).mclk_touched).write(false);
            core::ptr::addr_of_mut!((*hardware).mclk_scope_checked).write(false);
            core::ptr::addr_of_mut!((*hardware).mclk_supported).write(false);
            core::ptr::addr_of_mut!((*hardware).thermal_guard).write(
                gp10x_mclk_p0::ThermalGuard::from_persisted_latch(thermal_hard_latched),
            );
            core::ptr::addr_of_mut!((*hardware).thermal_last_sample_ns).write(0);
            core::ptr::addr_of_mut!((*hardware).boost_tick_last_ns).write(0);
            core::ptr::addr_of_mut!((*hardware).boost3).write(boost3);
            core::ptr::addr_of_mut!((*hardware).idle).write(gp10x_idle::IdleFloor::new(None));
            core::ptr::addr_of_mut!((*hardware).idle_minimums).write(None);
            core::ptr::addr_of_mut!((*data).boost).write(gp107_boost::State::default());
            core::ptr::addr_of_mut!((*data).owners).write(KernelVec::new());
        }
        Ok(Self { storage })
    }

    fn data(&mut self) -> &mut RuntimeClockData {
        unsafe { &mut *self.storage.ptr.as_ptr().cast::<RuntimeClockData>() }
    }
}

impl Drop for RuntimeClock {
    fn drop(&mut self) {
        let data = self.data();
        data.owners.clear_and_free();
        unsafe { core::ptr::drop_in_place(data) }
    }
}

impl ClockHardware {
    /// Reports the MCLK failure latch at error level the one time it is set. A latched
    /// MCLK failure alone does not retire the runtime — it keeps serving at the retained
    /// clocks and rail, and without this only bring-up notes would record that boost is
    /// refused and the memory clock is unverified. A latch that coincides with a poisoned
    /// PMU queue (or exhausted rollback retries) and a pending rollback is retired by the
    /// worker like any other unrecoverable rollback.
    fn report_new_mclk_latch(&self, pci: *mut core::ffi::c_void, latched_before: bool) {
        if self.mclk_restore_failed && !latched_before {
            unsafe { nv_rs_gp10x_mclk_latch_log(pci) };
        }
    }

    fn at_baseline(&self) -> bool {
        !self.raised
            && !self.clock_changed
            && !self.voltage_changed
            && !self.mclk_p0_active
            && !self.mclk_restore_failed
    }

    fn rated_point(&self) -> OperatingPoint {
        gp10x_boost3::select_rated_operating_point(
            self.peak,
            self.boost3
                .as_deref()
                .map(|b3| (b3.ladder(), b3.rated_point)),
        )
    }

    fn raise(
        &mut self,
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
    ) -> Result<(), gp107_boost::DemandError> {
        if self.mclk_restore_failed || self.thermal_guard.is_latched() {
            return Err(gp107_boost::latched_demand_error(
                INVALID_STATE,
                self.thermal_guard.is_latched(),
                self.at_baseline(),
            ));
        }
        self.raise_unlatched(io, transport)
            .map_err(gp107_boost::DemandError::Unverified)
    }

    fn raise_unlatched(
        &mut self,
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
    ) -> Result<(), NvStatus> {
        if self.raised {
            return Ok(());
        }
        if self.has_pending_rollback() && !self.can_retry_rollback(transport) {
            return Err(gp107_boost::RESET_REQUIRED);
        }
        self.leave_idle(io, transport)?;
        self.restore(io, transport)?;
        // Decide the MCLK scope from register reads alone, before the rail or any clock moves:
        // a board outside the observed scope boosts its core clocks and leaves DRAM at P8.
        let mclk_p0 = self.gp102 && unsafe { nv_rs_gp10x_mclk_p0() } == 3
            && !self.thermal_guard.p0_denied()
            && self.mclk_in_scope(io)?;
        let target = self.rated_point();
        let packet: &mut [u8; gp107_clock_transition::REQUEST_BYTES] =
            self.packet.bytes_mut().try_into().map_err(|_| INVALID_STATE)?;
        let (duty, actual_uv) = BoardGroups::read_vid(io, &self.vid)?;
        let clocks = BoardGroups::read_fll_requests(io, self.fll.bytes(), self.gp102)?;
        if self.vid.expected_duty(actual_uv)? != duty
            || actual_uv != BoardGroups::read_logic_voltage(io, transport)?
            || (!self.gp102 && actual_uv < target.rail.minimum_uv)
            || actual_uv >= target.rail.target_uv
            || clocks.gpc_khz >= target.clocks.gpc_khz
            || clocks.xbar_khz > target.clocks.xbar_khz
            || clocks.sys_khz > target.clocks.sys_khz
        {
            return Err(INVALID_STATE);
        }
        self.baseline = OperatingPoint {
            clocks,
            rail: LogicRail {
                target_uv: actual_uv,
                minimum_uv: actual_uv,
            },
        };
        io.note(0x4c47_01a6, duty);
        let result = (|| {
            let raised = BoardGroups::set_verified_voltage(
                io,
                transport,
                &self.vid,
                target.rail,
                packet,
                &mut self.voltage_changed,
                self.gp102,
            )?;
            io.note(0x4c47_01a7, raised);
            io.note(0x4c47_01aa, 1);
            self.clock_changed = true;
            BoardGroups::request_fll(io, transport, target, true, packet)?;
            BoardGroups::verify_fll(io, self.fll.bytes(), target.clocks, self.gp102)?;
            Ok(())
        })();
        if let Err(error) = result {
            // An exhausted rollback belongs to the runtime, even when the
            // first acquire failed and the caller owns no boost reference.
            let rollback = self.restore_with_retries(io, transport);
            return Err(gp107_boost::failed_acquire_status(error, rollback));
        }
        if mclk_p0 {
            // An untouched failure leaves `mclk_restore_failed` clear, so this restore
            // lowers the core clocks and the rail again; a touched one refuses to, and the
            // boost point is then retained with no owner: that is `RESET_REQUIRED`, not an
            // ordinary rejection. A latched MCLK failure alone does not retire the runtime
            // (and skips periodic rollback retries); a latch that coincides with a poisoned
            // PMU queue (or exhausted rollback retries) and this pending rollback is retired
            // by the worker like any other unrecoverable rollback.
            if let Err(error) = self.raise_mclk_p0(io, transport) {
                let rollback = self.restore(io, transport);
                return Err(gp107_boost::failed_acquire_status(error, rollback));
            }
        }
        self.raised = true;
        self.current = target;
        if let Some(b3) = self.boost3.as_mut() {
            if !b3.faulted {
                let rated_idx = b3.ladder().rated_idx();
                b3.rated_point = target;
                b3.last_logged_khz = target.clocks.gpc_khz;
                b3.job_idle.start_session();
                b3.job_mem_lowered = false;
                if b3.gov.on_raise_at(rated_idx) {
                    b3.hold.start_session();
                    b3.inject_transition_56 = false;
                    b3.last_unmet_power_limit_mw = 0;
                    b3.last_step_ns = 0;
                    b3.last_refresh_ns = io.clock.monotonic_ns();
                    b3.fast_tick_on = true;
                    unsafe { nv_rs_runtime_set_fast_tick(io.aperture.guard.pci_token(), true) };
                } else {
                    b3.fast_tick_on = false;
                }
            }
        }
        io.note(0x4c47_01b3, target.clocks.gpc_khz);
        Ok(())
    }

    fn has_pending_rollback(&self) -> bool {
        !self.raised && (self.clock_changed || self.voltage_changed)
    }

    fn can_retry_rollback(&self, transport: &pmu_fbq::Transport) -> bool {
        !transport.has_failed() && self.rollback_retries < LIVE_ROLLBACK_RETRIES
    }

    #[inline(never)]
    fn restore_with_retries(
        &mut self,
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
    ) -> Result<(), NvStatus> {
        let mut restored = self.restore(io, transport);
        while restored.is_err() && self.can_retry_rollback(transport) {
            restored = self.retry_rollback(io, transport);
        }
        restored
    }

    #[inline(never)]
    fn retry_rollback(
        &mut self,
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
    ) -> Result<(), NvStatus> {
        if !self.can_retry_rollback(transport) {
            return Err(INVALID_STATE);
        }
        self.rollback_retries += 1;
        io.note(0x4c47_01bd, u32::from(self.rollback_retries));
        self.restore(io, transport)
    }

    #[inline(never)]
    fn restore(
        &mut self,
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
    ) -> Result<(), NvStatus> {
        if self.gp102 {
            if !transport.has_failed() {
                self.leave_job_idle(io, transport, true);
            }
            return gp107_boost::settle_retry_budget(
                self.restore_gp102(io, transport),
                &mut self.rollback_retries,
            );
        }
        if !self.voltage_changed && !self.clock_changed {
            return Ok(());
        }
        self.raised = false;
        if transport.has_failed() {
            io.note(0x4c47_01be, INVALID_STATE.0);
            return Err(INVALID_STATE);
        }
        let packet: &mut [u8; gp107_clock_transition::REQUEST_BYTES] = self
            .packet
            .bytes_mut()
            .try_into()
            .map_err(|_| INVALID_STATE)?;
        let fll_needed_restore = self.clock_changed;
        if fll_needed_restore {
            if !self.fll_restore_accepted {
                BoardGroups::request_fll(io, transport, self.baseline, false, packet)?;
                self.fll_restore_accepted = true;
            }
            BoardGroups::verify_fll(io, self.fll.bytes(), self.baseline.clocks, self.gp102)
                .inspect_err(|status| io.note(0x4c47_01b9, status.0))?;
            self.clock_changed = false;
            self.fll_restore_accepted = false;
            io.note(0x4c47_01ae, 1);
        }
        if self.voltage_changed {
            // A previous restore attempt may have reached the FLL baseline
            // before failing to lower the rail. Verify it is still there.
            if !fll_needed_restore {
                BoardGroups::verify_fll(io, self.fll.bytes(), self.baseline.clocks, self.gp102)
                    .inspect_err(|status| io.note(0x4c47_01b9, status.0))?;
            }
            let target = self.baseline.rail.target_uv;
            let duty = self.vid.expected_duty(target)?;
            if !self.voltage_restore_accepted {
                BoardGroups::set_logic_voltage(
                    io,
                    transport,
                    self.baseline.rail,
                    packet,
                    &mut self.voltage_changed,
                    false,
                )
                .inspect_err(|status| io.note(0x4c47_01ba, status.0))?;
                self.voltage_restore_accepted = true;
            }
            BoardGroups::verify_voltage(io, transport, &self.vid, duty, target)
                .inspect_err(|status| io.note(0x4c47_01bb, status.0))?;
            self.voltage_changed = false;
            self.voltage_restore_accepted = false;
            io.note(0x4c47_01a8, duty);
        }
        gp107_boost::settle_retry_budget(Ok(()), &mut self.rollback_retries)
    }
}

impl ClockHardware {
    fn restore_gp102(&mut self, io: &mut PmuIo<'_, '_>, transport: &mut pmu_fbq::Transport) -> Result<(), NvStatus> {
        unsafe { nv_rs_runtime_set_fast_tick(io.aperture.guard.pci_token(), false) };
        if let Some(b3) = self.boost3.as_mut() {
            b3.fast_tick_on = false;
            b3.inject_transition_56 = false;
            b3.last_unmet_power_limit_mw = 0;
        }
        let transport_failed = transport.has_failed();
        let mclk_p0_active = self.mclk_p0_active;
        let fll = self.fll.bytes();
        let vid = &self.vid;
        let baseline = self.baseline;
        let active_subp0 = self.mclk_active_subp0;
        let seq_buf = self.seq_buf.as_mut().ok_or(INVALID_STATE)?;
        let packet_buf = &mut self.packet;
        let mclk_active_flag = &mut self.mclk_p0_active;
        let pci = io.aperture.guard.pci_token();
        let mut ctx = (io, transport, seq_buf, packet_buf, mclk_active_flag);
        let res = gp10x_mclk_p0::restore_mclk_clock_and_voltage(
            &mut ctx,
            transport_failed,
            gp10x_mclk_p0::RestoreFlags {
                mclk_restore_failed: &mut self.mclk_restore_failed,
                mclk_p0_active,
                clock_changed: &mut self.clock_changed,
                voltage_changed: &mut self.voltage_changed,
                raised: &mut self.raised,
            },
            |(io, transport, seq_buf, _, mclk_active_flag)| {
                Self::restore_mclk_p8_inner(io, transport, seq_buf, active_subp0, mclk_active_flag)
            },
            |(io, transport, _, packet_buf, _)| {
                let packet: &mut [u8; gp107_clock_transition::REQUEST_BYTES] =
                    packet_buf.bytes_mut().try_into().map_err(|_| INVALID_STATE)?;
                BoardGroups::set_fll_requests(io, transport, fll, baseline, false, packet)?;
                io.note(0x4c47_01ae, 1);
                Ok(())
            },
            |(io, transport, _, packet_buf, _)| {
                BoardGroups::lower_gp102_rail(io, transport, fll, vid, baseline, packet_buf)
            },
        );
        if res.is_ok() {
            let (io_ref, transport_ref, _, _, _) = ctx;
            self.current = self.baseline;
            if let Some(b3) = self.boost3.as_mut() {
                let idle_mw = if !transport_ref.has_failed() {
                    Session::query_pmgr_power_mw(
                        io_ref,
                        transport_ref,
                        b3.cfg.ina3221,
                        &mut b3.pmgr_status,
                        false,
                        None,
                    )
                    .ok()
                    .flatten()
                    .unwrap_or(0)
                } else {
                    0
                };
                let eff_cap_mw = b3.effective_power_limit_mw(io_ref);
                crate::rmapi_node::gp10x_publish_power_volt(
                    pci,
                    Some(self.baseline.rail.target_uv),
                    idle_mw,
                    eff_cap_mw,
                    Some(self.shown_idle_gpc_khz() / 2000),
                );
            }
        }
        res
    }

    fn shown_idle_gpc_khz(&self) -> u32 {
        match self.idle.point() {
            Some(idle) if self.idle.is_low() => idle.gpc_khz,
            _ => self.baseline.clocks.gpc_khz,
        }
    }

    fn log_idle(&self, pci: *mut c_void, event: u32, status: u32) {
        let idle = self.idle.point().unwrap_or(self.baseline.clocks);
        let base = self.baseline.clocks;
        let low = self.idle_minimums.unwrap_or(FllClocks { gpc_khz: 0, xbar_khz: 0, sys_khz: 0 });
        let khz = [
            idle.gpc_khz, idle.xbar_khz, idle.sys_khz, base.gpc_khz, base.xbar_khz, base.sys_khz,
            low.gpc_khz, low.xbar_khz, low.sys_khz,
        ];
        unsafe { nv_rs_gp10x_idle_log(pci, event, status, khz.as_ptr()) };
    }

    fn idle_step(
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
        fll: &[u8],
        vid: &gp107_voltage::ThermalVid,
        packet_buf: &mut ImageBuffer,
        rail: LogicRail,
        clocks: FllClocks,
        ascending: bool,
    ) -> Result<(), NvStatus> {
        if transport.has_failed() {
            return Err(INVALID_STATE);
        }
        let packet: &mut [u8; gp107_clock_transition::REQUEST_BYTES] =
            packet_buf.bytes_mut().try_into().map_err(|_| INVALID_STATE)?;
        let point = OperatingPoint { clocks, rail };
        BoardGroups::set_fll_requests(io, transport, fll, point, ascending, packet)?;
        let duty = vid.expected_duty(rail.target_uv)?;
        if BoardGroups::read_vid(io, vid)? != (duty, rail.target_uv) {
            return Err(INVALID_STATE);
        }
        Ok(())
    }

    fn publish_idle_clock(&mut self, io: &mut PmuIo<'_, '_>) {
        let gpc_mhz = Some(self.shown_idle_gpc_khz() / 2000);
        let uv = self.baseline.rail.target_uv;
        if let Some(b3) = self.boost3.as_mut() {
            let cap_mw = b3.effective_power_limit_mw(io);
            let pci = io.aperture.guard.pci_token();
            crate::rmapi_node::gp10x_publish_transition_volt(pci, uv, cap_mw, gpc_mhz);
        }
    }

    fn leave_idle(
        &mut self,
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
    ) -> Result<(), NvStatus> {
        if !self.idle.is_low() {
            return Ok(());
        }
        let pci = io.aperture.guard.pci_token();
        let (fll, vid, baseline) = (self.fll.bytes(), &self.vid, self.baseline);
        let packet_buf = &mut self.packet;
        let left = self.idle.leave(baseline.clocks, |clocks, ascending| {
            Self::idle_step(io, transport, fll, vid, packet_buf, baseline.rail, clocks, ascending)
        });
        match left {
            Ok(_) => {
                if self.idle.entries() == 1 {
                    self.log_idle(pci, IDLE_LOG_LEFT, 0);
                }
                self.publish_idle_clock(io);
                Ok(())
            }
            Err(status) => {
                self.log_idle(pci, IDLE_LOG_LEAVE_FAILED, status.0);
                Err(status)
            }
        }
    }

    fn service_idle(
        &mut self,
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
        quiet: bool,
    ) {
        if self.idle.point().is_none() {
            return;
        }
        let quiet = quiet
            && !self.mclk_p0_active
            && !self.mclk_restore_failed
            && !self.thermal_guard.is_latched();
        let enabled = unsafe { nv_rs_gp10x_idle_p8() } != 0;
        let delay_ns = u64::from(unsafe { nv_rs_idle_pstate_delay_s() }) * 1_000_000_000;
        let now_ns = io.clock.monotonic_ns();
        let pci = io.aperture.guard.pci_token();
        let (fll, vid, baseline) = (self.fll.bytes(), &self.vid, self.baseline);
        let packet_buf = &mut self.packet;
        let event = self.idle.tick(enabled, quiet, now_ns, delay_ns, baseline.clocks, |clocks, ascending| {
            Self::idle_step(io, transport, fll, vid, packet_buf, baseline.rail, clocks, ascending)
        });
        let Some(event) = event else { return };
        match event {
            gp10x_idle::Event::Entered => {
                if self.idle.entries() == 1 {
                    self.log_idle(pci, IDLE_LOG_ENTERED, 0);
                }
            }
            gp10x_idle::Event::Left => {}
            gp10x_idle::Event::EnterFailedRestored(status) => {
                self.log_idle(pci, IDLE_LOG_ENTER_FAILED, status.0);
            }
            gp10x_idle::Event::EnterFailedUnrestored(status) => {
                self.log_idle(pci, IDLE_LOG_ENTER_FAILED_LOW, status.0);
            }
        }
        self.publish_idle_clock(io);
    }

    fn boost3_fast_tick(&self) -> bool {
        self.boost3.as_ref().is_some_and(|b3| b3.fast_tick_on)
    }

    fn clear_boost3_session_latch(&mut self) {
        if let Some(b3) = self.boost3.as_mut() {
            let rated_idx = b3.ladder().rated_idx();
            b3.gov.reset_at(rated_idx);
        }
    }

    fn boost3_above_rated(&self) -> bool {
        self.raised && gp10x_boost3::above_rated(self.current, self.rated_point())
    }

    #[inline(never)]
    fn transition_operating_point(
        &mut self,
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
        target: OperatingPoint,
    ) -> Result<(), NvStatus> {
        if target.rail.target_uv > gp10x_boost3::MAX_BOOST3_VOLTAGE_UV
            || target.rail.minimum_uv == 0
            || target.rail.target_uv < target.rail.minimum_uv
            || target.clocks.gpc_khz == 0
            || target.clocks.gpc_khz > u32::from(gp10x_boost3::MAX_BOOST3_GPC2_MHZ) * 1000
        {
            return Err(NvStatus::INVALID_ARGUMENT);
        }
        if target == self.current {
            return Ok(());
        }
        // A failure after the first request leaves the point unverified, not unchanged.
        let mut current = self.current;
        let mut ctx = (&mut *self, io, transport);
        let applied = gp10x_boost3::track_transition(
            &mut ctx,
            &mut current,
            target,
            |(hw, io, transport), cur, target| hw.apply_operating_point(io, transport, cur, target),
        );
        self.current = current;
        applied
    }

    #[inline(never)]
    fn apply_operating_point(
        &mut self,
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
        cur: OperatingPoint,
        target: OperatingPoint,
    ) -> Result<(), NvStatus> {
        let packet: &mut [u8; gp107_clock_transition::REQUEST_BYTES] =
            self.packet.bytes_mut().try_into().map_err(|_| INVALID_STATE)?;
        if target.rail.target_uv > cur.rail.target_uv {
            // Raising: voltage first, then clocks (ascending).
            let mut voltage_set = false;
            let _ = BoardGroups::set_verified_voltage(
                io,
                transport,
                &self.vid,
                target.rail,
                packet,
                &mut voltage_set,
                true,
            )?;
            BoardGroups::set_fll_requests(io, transport, self.fll.bytes(), target, true, packet)?;
        } else if target.rail.target_uv < cur.rail.target_uv {
            // Lowering: clocks first (descending), then voltage.
            BoardGroups::set_fll_requests(io, transport, self.fll.bytes(), target, false, packet)?;
            let mut voltage_set = false;
            let _ = BoardGroups::set_verified_voltage(
                io,
                transport,
                &self.vid,
                target.rail,
                packet,
                &mut voltage_set,
                true,
            )?;
        } else {
            let ascending = target.clocks.gpc_khz >= cur.clocks.gpc_khz;
            BoardGroups::set_fll_requests(io, transport, self.fll.bytes(), target, ascending, packet)?;
        }
        Ok(())
    }

    #[inline(never)]
    fn emit_boost3_transition(
        &mut self,
        io: &PmuIo<'_, '_>,
        point: OperatingPoint,
        power_mw: Option<u32>,
        force_note: bool,
    ) {
        let eff_power_cap_mw = if let Some(b3) = self.boost3.as_mut() {
            if force_note || point.clocks.gpc_khz != b3.last_logged_khz {
                b3.last_logged_khz = point.clocks.gpc_khz;
                io.note(0x4c47_0268, point.clocks.gpc_khz);
                io.note(0x4c47_0269, point.rail.target_uv);
                io.note(0x4c47_026a, power_mw.unwrap_or(0));
            }
            b3.effective_power_limit_mw(io)
        } else {
            0
        };
        let pci = io.aperture.guard.pci_token();
        let gpc_mhz = Some(point.clocks.gpc_khz / 2000);
        if power_mw.is_some() {
            // The reading was taken before this transition. Publishing it again
            // would stamp it with the completion time and revive an expired sample.
            crate::rmapi_node::gp10x_publish_transition_volt(
                pci,
                point.rail.target_uv,
                eff_power_cap_mw,
                gpc_mhz,
            );
        } else {
            crate::rmapi_node::gp10x_publish_power_volt(
                pci,
                Some(point.rail.target_uv),
                0,
                eff_power_cap_mw,
                gpc_mhz,
            );
        }
    }

    #[inline(never)]
    fn fail_closed_step_down(
        &mut self,
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
        rated: OperatingPoint,
        power_mw: Option<u32>,
    ) -> Result<(), NvStatus> {
        self.leave_job_idle(io, transport, false);
        let pci = io.aperture.guard.pci_token();
        let eff_power_cap_mw = self
            .boost3
            .as_mut()
            .map_or(0, |b3| b3.effective_power_limit_mw(io));
        if !self.raised {
            crate::rmapi_node::gp10x_publish_power_volt(
                pci,
                Some(self.current.rail.target_uv),
                power_mw.unwrap_or(0),
                eff_power_cap_mw,
                None,
            );
            return Ok(());
        }
        // The step-down can outlive the sample. Record it now; completion publishes
        // the rail without stamping this reading again.
        if let Some(mw) = power_mw {
            let volt_uv = self.current.rail.target_uv;
            crate::rmapi_node::gp10x_publish_power_volt(
                pci,
                Some(volt_uv),
                mw,
                eff_power_cap_mw,
                None,
            );
        }
        let mut current = self.current;
        let mut ctx = (self, io, transport);
        let outcome = gp10x_boost3::execute_fail_closed_step_down(
            &mut ctx,
            &mut current,
            rated,
            |(_, _, transport)| transport.has_failed(),
            |(hw, io, transport), target| {
                let inject_56 = hw.boost3.as_mut().is_some_and(|b3| {
                    let armed = b3.inject_transition_56;
                    b3.inject_transition_56 = false;
                    armed
                });
                if inject_56 {
                    io.note(0x4c47_026c, (1u32 << 24) | (0xfeu32 << 16) | NvStatus::NOT_SUPPORTED.0);
                    return Err(NvStatus::NOT_SUPPORTED);
                }
                hw.transition_operating_point(io, transport, target)
            },
            |(hw, io, transport), clocks_at_cur_rail| {
                let packet: &mut [u8; gp107_clock_transition::REQUEST_BYTES] =
                    hw.packet.bytes_mut().try_into().map_err(|_| INVALID_STATE)?;
                BoardGroups::set_fll_requests(io, transport, hw.fll.bytes(), clocks_at_cur_rail, false, packet)
            },
            |(hw, io, transport), rated_rail| {
                let packet: &mut [u8; gp107_clock_transition::REQUEST_BYTES] =
                    hw.packet.bytes_mut().try_into().map_err(|_| INVALID_STATE)?;
                BoardGroups::set_verified_voltage(
                    io,
                    transport,
                    &hw.vid,
                    rated_rail,
                    packet,
                    &mut false,
                    true,
                )
                .map(|_| ())
            },
            |(hw, io, transport)| hw.restore(io, transport),
        );
        let (hw, io, transport) = ctx;
        let confirmed = outcome.unconfirmed().map_or(Ok(()), Err);
        if confirmed.is_err() {
            if let Some(b3) = hw.boost3.as_mut().filter(|b3| !b3.retire_requested) {
                b3.retire_requested = true;
                io.note(0x4c47_027e, hw.current.clocks.gpc_khz);
            }
        }
        match outcome {
            gp10x_boost3::FailClosedOutcome::AlreadyAtRated => {
                crate::rmapi_node::gp10x_publish_power_volt(
                    pci,
                    Some(hw.current.rail.target_uv),
                    power_mw.unwrap_or(0),
                    eff_power_cap_mw,
                    Some(hw.current.clocks.gpc_khz / 2000),
                );
            }
            gp10x_boost3::FailClosedOutcome::SteppedToRated => {
                hw.current = current;
                hw.emit_boost3_transition(io, current, power_mw, true);
            }
            gp10x_boost3::FailClosedOutcome::SteppedToRatedTwoPhase(err) => {
                io.note(0x4c47_026f, err.0);
                io.note(0x4c47_026b, 6u32 << 16 | 1);
                hw.current = current;
                if let Some(b3) = hw.boost3.as_mut() {
                    let rated_idx = b3.ladder().rated_idx();
                    b3.gov.record_transition_failure_at(rated_idx);
                    b3.fast_tick_on = false;
                }
                unsafe { nv_rs_runtime_set_fast_tick(pci, false) };
                hw.emit_boost3_transition(io, current, None, true);
            }
            gp10x_boost3::FailClosedOutcome::RestoredToBaseline(err) => {
                io.note(0x4c47_026f, err.0);
                io.note(0x4c47_026b, 6u32 << 16 | 2);
                if let Some(b3) = hw.boost3.as_mut() {
                    let rated_idx = b3.ladder().rated_idx();
                    b3.gov.record_transition_failure_at(rated_idx);
                    b3.fast_tick_on = false;
                }
                unsafe { nv_rs_runtime_set_fast_tick(pci, false) };
            }
            gp10x_boost3::FailClosedOutcome::Failed { err, clocks_lowered } => {
                if clocks_lowered {
                    hw.current.clocks = current.clocks;
                }
                io.note(0x4c47_026f, err.0);
                if let Some(b3) = hw.boost3.as_mut() {
                    let rated_idx = b3.ladder().rated_idx();
                    b3.gov.record_transition_failure_at(rated_idx);
                    b3.fast_tick_on = false;
                    if transport.has_failed() {
                        b3.faulted = true;
                    }
                }
                unsafe { nv_rs_runtime_set_fast_tick(pci, false) };
                let volt_uv = if transport.has_failed() {
                    0
                } else {
                    hw.current.rail.target_uv
                };
                let gpc_mhz = if transport.has_failed() {
                    Some(0)
                } else {
                    Some(hw.current.clocks.gpc_khz / 2000)
                };
                crate::rmapi_node::gp10x_publish_power_volt(
                    pci,
                    Some(volt_uv),
                    0,
                    eff_power_cap_mw,
                    gpc_mhz,
                );
            }
        }
        confirmed
    }

    #[inline(never)]
    fn step_down_boost3_to_rated(
        &mut self,
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
    ) -> Result<(), NvStatus> {
        let rated = self.rated_point();
        if let Some(b3) = self.boost3.as_mut() {
            let rated_idx = b3.ladder().rated_idx();
            b3.gov.rebase(rated_idx);
        }
        if self.raised {
            return self.fail_closed_step_down(io, transport, rated, None);
        }
        Ok(())
    }

    #[inline(never)]
    fn refresh_boost3_curve(
        &mut self,
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
        now: u64,
    ) -> Result<(), NvStatus> {
        let rom = self.rom.as_ref().ok_or(INVALID_STATE)?.bytes();
        let fll = self.fll.bytes();
        let vid = &self.vid;
        let peak_gpc_khz = self.peak.clocks.gpc_khz;
        let running_khz = self.current.clocks.gpc_khz;
        let Some(b3) = self.boost3.as_mut() else {
            return Ok(());
        };
        b3.last_refresh_ns = now;
        let vrel = match Session::query_vfe_vrel_uv(io, transport, &mut b3.vfe_get_buf) {
            Ok(Some(uv)) => uv,
            Ok(None) => return Err(INVALID_STATE),
            Err(err) => return Err(err),
        };
        b3.vrel_uv = vrel;
        BoardGroups::read_clock_curve_ex(io, transport, b3.vf_status.bytes_mut(), false)?;
        let b3: &mut Boost3State = b3;
        let prev_rated = b3.rated_point();
        let vf_bytes = b3.vf_status.bytes();
        // Refresh rated_point from live temperature-compensated VF curve so warm re-acquires
        // and step-downs never request a stale cold-boot voltage below the live VF floor;
        // `self.peak` remains a frequency bound only.
        let live_rated = gp107_clock_transition::boost_operating_point(rom, fll, vf_bytes).ok();
        let rated_point = gp10x_boost3::select_refreshed_rated_point(
            prev_rated,
            live_rated,
            peak_gpc_khz,
            |uv| vid.expected_duty(uv).is_ok(),
        );
        let delta = b3.cfg.factory_delta_khz;
        let ladder = unsafe { &mut *b3.ladder.ptr.as_ptr().cast::<gp10x_boost3::Boost3Ladder>() };
        ladder.populate_from_curve(rom, fll, vf_bytes, rated_point, delta, vrel)?;
        b3.rated_point = rated_point;
        // The rebuild can move every index: put the governor back on the running point.
        b3.gov.rebase(ladder.index_at_or_below(running_khz));
        Ok(())
    }

    /// The PMU transport died during a governor tick. Above rated, the step-down cannot be
    /// issued: it fails and requests retirement. At or below rated nothing needs lowering.
    #[inline(never)]
    fn boost3_transport_lost(
        &mut self,
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
        eff_power_limit_mw: u32,
    ) {
        let pci = io.aperture.guard.pci_token();
        let rated = self.rated_point();
        let _ = self.fail_closed_step_down(io, transport, rated, None);
        if let Some(b3) = self.boost3.as_mut() {
            b3.faulted = true;
            b3.fast_tick_on = false;
        }
        unsafe { nv_rs_runtime_set_fast_tick(pci, false) };
        crate::rmapi_node::gp10x_publish_power_volt(pci, Some(0), 0, eff_power_limit_mw, Some(0));
        io.note(0x4c47_026f, INVALID_STATE.0);
    }

    #[inline(never)]
    fn service_boost3(
        &mut self,
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
    ) {
        if self.mclk_restore_failed || self.thermal_guard.is_latched() {
            return;
        }
        let Some((cfg, last_step_ns, last_refresh_ns, faulted, latched, rated)) =
            self.boost3.as_ref().map(|b3| {
                (
                    b3.cfg,
                    b3.last_step_ns,
                    b3.last_refresh_ns,
                    b3.faulted,
                    b3.gov.is_latched(),
                    b3.rated_point(),
                )
            })
        else {
            return;
        };
        if transport.has_failed() {
            // Whatever killed the transport, nothing on the tick can lower an above-rated
            // point any more: the step-down reports that and asks for retirement.
            if self.raised && gp10x_boost3::above_rated(self.current, rated) {
                let _ = self.fail_closed_step_down(io, transport, rated, None);
            }
            return;
        }
        if faulted {
            return;
        }
        let pci = io.aperture.guard.pci_token();
        let now = io.clock.monotonic_ns();
        if !self.raised {
            // Keep hwmon power1_average live at 1 Hz while idle; publish 0 (-ENODATA) on failure.
            if last_step_ns != 0
                && now.wrapping_sub(last_step_ns) < gp10x_boost3::BOOST3_CURVE_REFRESH_NS
            {
                return;
            }
            if let Some(b3) = self.boost3.as_mut() {
                b3.last_step_ns = now;
                let mw = Session::query_pmgr_power_mw(
                    io,
                    transport,
                    cfg.ina3221,
                    &mut b3.pmgr_status,
                    false,
                    None,
                )
                .ok()
                .flatten()
                .unwrap_or(0);
                let eff_cap_mw = b3.effective_power_limit_mw(io);
                crate::rmapi_node::gp10x_publish_power_volt(
                    pci,
                    Some(self.baseline.rail.target_uv),
                    mw,
                    eff_cap_mw,
                    None,
                );
            }
            return;
        }
        if latched {
            // Context is latched at rated after repeated failures; ensure clocks are never boosted.
            if gp10x_boost3::above_rated(self.current, rated) {
                let _ = self.fail_closed_step_down(io, transport, rated, None);
                return;
            }
            if let Some(b3) = self.boost3.as_mut() {
                let rated_idx = b3.ladder().rated_idx();
                if b3.gov.transition_retry_due(now, rated_idx) {
                    io.note(0x4c47_026b, (8u32 << 16) | (b3.gov.transition_retries() & 0xffff));
                    b3.hold.start_session();
                    b3.last_step_ns = now;
                    b3.fast_tick_on = true;
                    unsafe { nv_rs_runtime_set_fast_tick(pci, true) };
                }
            }
            return;
        }
        if last_step_ns != 0
            && now.wrapping_sub(last_step_ns) < gp10x_boost3::BOOST3_TICK_INTERVAL_NS
        {
            return;
        }
        if let Some(b3) = self.boost3.as_mut() {
            b3.last_step_ns = now;
        }

        // Test-only one-shot transition 0x56 fault injection (mode 4).
        let inject =
            gp10x_boost3::Boost3InjectFault::from_param(unsafe { nv_rs_gp10x_boost3_inject_fault() });
        if inject == gp10x_boost3::Boost3InjectFault::TransitionNotSupportedOnce
            && consume_inject_fault(inject)
        {
            io.note(0x4c47_026f, NvStatus::NOT_SUPPORTED.0);
            if let Some(b3) = self.boost3.as_mut() {
                let rated_idx = b3.ladder().rated_idx();
                b3.gov.record_transition_failure_at(rated_idx);
                b3.fast_tick_on = false;
            }
            unsafe { nv_rs_runtime_set_fast_tick(pci, false) };
            let _ = self.fail_closed_step_down(io, transport, rated, None);
            return;
        }

        let temp_c = io
            .register(gp10x_mclk_p0::GP100_THERM_SENSOR_REG)
            .ok()
            .and_then(gp10x_mclk_p0::decode_gp100_temp_c);
        let mut fault = if temp_c.is_none() {
            gp10x_boost3::Boost3FaultKind::TempUnavailable
        } else {
            gp10x_boost3::Boost3FaultKind::None
        };
        let power_mw = if let Some(b3) = self.boost3.as_mut() {
            let b3: &mut Boost3State = b3;
            match Session::query_pmgr_power_mw(
                io,
                transport,
                cfg.ina3221,
                &mut b3.pmgr_status,
                true,
                Some(&mut b3.inject_transition_56),
            ) {
                Ok(Some(mw)) => Some(mw),
                Ok(None) => {
                    fault = gp10x_boost3::Boost3FaultKind::PowerImplausible;
                    None
                }
                Err(_) => {
                    fault = gp10x_boost3::Boost3FaultKind::PowerRpcError;
                    None
                }
            }
        } else {
            None
        };
        let eff_power_limit_mw = match self.boost3.as_mut() {
            Some(b3) => b3.effective_power_limit_mw(io),
            None => return,
        };
        if transport.has_failed() {
            self.boost3_transport_lost(io, transport, eff_power_limit_mw);
            return;
        }

        if fault == gp10x_boost3::Boost3FaultKind::None
            && now.wrapping_sub(last_refresh_ns) >= gp10x_boost3::BOOST3_CURVE_REFRESH_NS
        {
            if self.refresh_boost3_curve(io, transport, now).is_err() {
                fault = gp10x_boost3::Boost3FaultKind::CurveRefreshError;
            }
            if transport.has_failed() {
                self.boost3_transport_lost(io, transport, eff_power_limit_mw);
                return;
            }
        }

        let Some(climb) = self.service_job_idle(io, transport, now, power_mw, eff_power_limit_mw)
        else {
            return;
        };

        let mut average_active = false;
        let mut averaging_now = false;
        let mut hold_event: Option<(u32, u32)> = None;
        let (outcome, target, live_rated, floor_point, consec, sess, log_unmet, cur_idx, floor_idx) = {
            let Some(b3) = self.boost3.as_mut() else {
                return;
            };
            let b3: &mut Boost3State = b3;
            let eff_thermal_target_c = b3.effective_thermal_target_c(io);
            let eff_voltage_cap_uv = b3.effective_voltage_cap_uv(io);
            let len = b3.ladder().len();
            let rated_idx = b3.ladder().rated_idx();
            let floor_idx = gp10x_boost3::effective_floor_idx(
                rated_idx,
                b3.cfg.rated_power_mw,
                eff_power_limit_mw,
                b3.cfg.thermal_target_c,
                eff_thermal_target_c,
            );
            let cap_idx = b3.ladder().cap_index_for_voltage(eff_voltage_cap_uv);
            let cur_idx = b3.gov.current_idx();
            let average_asked = unsafe { nv_rs_gp10x_power_hold_avg() } != 0;
            if average_asked && power_mw.is_none() {
                if let Some(reason) = b3.hold.average_sensor_failed() {
                    hold_event = Some((reason as u32, 0));
                }
            }
            let governor_power_mw = match power_mw {
                Some(sample_mw) if b3.hold.average_active(average_asked) => {
                    average_active = true;
                    if b3.hold.announce_average() {
                        hold_event = Some((0, gp10x_boost3::AVERAGE_HOLD_CEILING_OVER_MW));
                    }
                    let ladder = unsafe {
                        &*b3.ladder.ptr.as_ptr().cast::<gp10x_boost3::Boost3Ladder>()
                    };
                    b3.hold.observe(ladder, sample_mw, cur_idx);
                    if b3.hold.average_steady() {
                        averaging_now = true;
                        Some(b3.hold.governor_input_mw(ladder, cur_idx, sample_mw))
                    } else {
                        Some(sample_mw)
                    }
                }
                other => other,
            };
            b3.gov.set_step_up_headroom_mw(if averaging_now {
                0
            } else {
                gp10x_boost3::BOOST3_STEP_UP_HEADROOM_MW
            });
            let outcome = b3.gov.step_with_floor(
                temp_c,
                governor_power_mw,
                fault,
                len,
                rated_idx,
                floor_idx,
                cap_idx,
                eff_power_limit_mw,
                eff_thermal_target_c,
                self.thermal_guard.p0_denied(),
            );
            let log_unmet = if outcome.power_limit_unmet {
                if outcome.power_limit_unmet_entered
                    || b3.last_unmet_power_limit_mw != eff_power_limit_mw
                {
                    b3.last_unmet_power_limit_mw = eff_power_limit_mw;
                    true
                } else {
                    false
                }
            } else {
                b3.last_unmet_power_limit_mw = 0;
                false
            };
            let rated_point = b3.rated_point();
            let target = b3.ladder().get(outcome.target_idx).unwrap_or(rated_point);
            let floor_point = b3.ladder().get(floor_idx).unwrap_or(rated_point);
            (
                outcome,
                target,
                rated_point,
                floor_point,
                b3.gov.consecutive_failures(),
                b3.gov.session_failures(),
                log_unmet,
                cur_idx,
                floor_idx,
            )
        };

        if let Some((event, value)) = hold_event {
            unsafe { nv_rs_gp10x_power_hold_log(pci, event, eff_power_limit_mw, value) };
        }
        if outcome.fail_closed {
            io.note(0x4c47_026b, ((fault as u32) << 16) | (consec & 0xffff));
            if outcome.newly_latched {
                io.note(0x4c47_026b, (5u32 << 16) | (sess & 0xffff));
                if let Some(b3) = self.boost3.as_mut() {
                    b3.fast_tick_on = false;
                }
                unsafe { nv_rs_runtime_set_fast_tick(pci, false) };
            }
            let _ = self.fail_closed_step_down(io, transport, live_rated, power_mw);
            return;
        }

        if outcome.recovered {
            io.note(0x4c47_026b, (7u32 << 16) | (sess & 0xffff));
        }

        let target = match (self.boost3.as_mut(), power_mw) {
            (Some(b3), Some(sample_mw)) => {
                let held_idx = {
                    let b3: &mut Boost3State = b3;
                    let ladder = unsafe {
                        &*b3.ladder.ptr.as_ptr().cast::<gp10x_boost3::Boost3Ladder>()
                    };
                    if average_active {
                        let (idx, fallback) = b3.hold.decide_average(
                            ladder,
                            sample_mw,
                            eff_power_limit_mw,
                            cur_idx,
                            outcome.target_idx,
                            floor_idx,
                        );
                        if let Some(reason) = fallback {
                            unsafe {
                                nv_rs_gp10x_power_hold_log(
                                    pci,
                                    reason as u32,
                                    eff_power_limit_mw,
                                    sample_mw,
                                )
                            };
                        }
                        idx
                    } else {
                        b3.hold.adjust(
                            ladder,
                            sample_mw,
                            eff_power_limit_mw,
                            cur_idx,
                            outcome.target_idx,
                            floor_idx,
                        )
                    }
                };
                if held_idx < outcome.target_idx {
                    b3.gov.rebase(held_idx);
                    b3.ladder().get(held_idx).unwrap_or(target)
                } else {
                    target
                }
            }
            _ => target,
        };

        if log_unmet {
            let draw_mw = power_mw.unwrap_or(0);
            io.note(0x4c47_0278, eff_power_limit_mw);
            io.note(0x4c47_0279, draw_mw);
            unsafe {
                nv_rs_gp10x_boost3_power_unmet_log(
                    pci,
                    eff_power_limit_mw,
                    draw_mw,
                    floor_point.clocks.gpc_khz / 2000,
                    floor_point.rail.target_uv / 1000,
                );
            }
        }

        // The requested rail is not a VID measurement. `None` leaves in0_input
        // invalid after a decode failure; power and clock still publish.
        let tick = gp107_voltage::steady_tick_publish(
            self.current.rail.target_uv,
            power_mw.unwrap_or(0),
            None,
        );
        crate::rmapi_node::gp10x_publish_power_volt(
            pci,
            tick.volt_uv,
            tick.power_mw,
            eff_power_limit_mw,
            tick.gpc_mhz,
        );

        let target = if !climb && target.clocks.gpc_khz > self.current.clocks.gpc_khz {
            if let Some(b3) = self.boost3.as_mut() {
                b3.gov.rebase(cur_idx);
            }
            self.current
        } else {
            target
        };

        if target != self.current {
            if let Err(err) = self.transition_operating_point(io, transport, target) {
                self.boost3_transition_failed(io, transport, live_rated, now, err);
                return;
            }
            self.emit_boost3_transition(io, target, power_mw, false);
        }
    }

    #[inline(never)]
    fn boost3_transition_failed(
        &mut self,
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
        live_rated: OperatingPoint,
        now: u64,
        err: NvStatus,
    ) {
        let pci = io.aperture.guard.pci_token();
        io.note(0x4c47_026f, err.0);
        if let Some(b3) = self.boost3.as_mut() {
            let rated_idx = b3.ladder().rated_idx();
            b3.gov.record_transition_failure_at(rated_idx);
            b3.fast_tick_on = false;
        }
        unsafe { nv_rs_runtime_set_fast_tick(pci, false) };
        let stepped = self.fail_closed_step_down(io, transport, live_rated, None);
        if stepped.is_ok() && self.raised && self.current == live_rated {
            if let Some(b3) = self.boost3.as_mut() {
                if !b3.retire_requested && b3.gov.arm_transition_retry(now) {
                    io.note(0x4c47_026b, (9u32 << 16) | (b3.gov.transition_retries() & 0xffff));
                }
            }
        }
    }

    fn gpu_busy(io: &mut PmuIo<'_, '_>) -> (bool, u32, u32) {
        let bad = |value: u32| (value >> 20) == 0xbad;
        match (io.register(0x40_0700), io.register(0x00_2640)) {
            (Ok(gr), Ok(eng)) => {
                (bad(gr) || bad(eng) || gr != 0 || (eng & 0x8000_0000) != 0, gr, eng)
            }
            (gr, eng) => (true, gr.unwrap_or(u32::MAX), eng.unwrap_or(u32::MAX)),
        }
    }

    #[inline(never)]
    fn service_job_idle(
        &mut self,
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
        now: u64,
        power_mw: Option<u32>,
        eff_power_limit_mw: u32,
    ) -> Option<bool> {
        let pci = io.aperture.guard.pci_token();
        let enabled = unsafe { nv_rs_gp10x_job_idle() } != 0;
        let low_clocks = gp10x_idle::job_low_clocks(self.idle_minimums, self.current.clocks)
            .or_else(|| {
                self.boost3.as_ref().filter(|b3| b3.job_idle.is_low()).map(|_| self.current.clocks)
            });
        let current = self.current;
        let (step, rated, rated_idx, busy, mem_lowered) = {
            let b3 = self.boost3.as_mut()?;
            if !enabled && !b3.job_idle.is_dropped() {
                return Some(true);
            }
            let busy = Self::gpu_busy(io);
            let step = b3.job_idle.tick(
                enabled,
                busy.0,
                now,
                current.clocks.gpc_khz,
                low_clocks.is_some(),
            );
            (step, b3.rated_point(), b3.ladder().rated_idx(), busy, b3.job_mem_lowered)
        };
        let entering_low = matches!(step, gp10x_idle::JobIdleStep::Low)
            && low_clocks.is_some_and(|clocks| clocks.gpc_khz < current.clocks.gpc_khz);
        let memory = gp10x_idle::job_memory_action(
            step,
            entering_low,
            unsafe { nv_rs_gp10x_job_idle_mem() } != 0 && self.gp102 && !self.mclk_restore_failed,
            self.mclk_p0_active,
            mem_lowered,
        );
        let mut hop_from = None;
        let (target, event, idx) = match step {
            gp10x_idle::JobIdleStep::Run { climb } => return Some(climb),
            gp10x_idle::JobIdleStep::Rated if current.clocks.gpc_khz <= rated.clocks.gpc_khz => {
                (current, None, None)
            }
            gp10x_idle::JobIdleStep::Rated => (rated, Some(JOB_IDLE_LOG_RATED), Some(rated_idx)),
            gp10x_idle::JobIdleStep::Low => match low_clocks {
                Some(_)
                    if memory == gp10x_idle::JobMemoryAction::Lower
                        && !self.job_idle_lower_memory(io, transport) =>
                {
                    return None;
                }
                Some(clocks) if entering_low => {
                    let event = if self.mclk_p0_active || !self.gp102 {
                        JOB_IDLE_LOG_LOW
                    } else {
                        JOB_IDLE_LOG_LOW_MEM_P8
                    };
                    (OperatingPoint { clocks, rail: current.rail }, Some(event), None)
                }
                _ => (current, None, None),
            },
            gp10x_idle::JobIdleStep::Resume { gpc_khz, from_low, churn_off } => {
                if churn_off {
                    unsafe { nv_rs_gp10x_job_idle_log(pci, JOB_IDLE_LOG_CHURN, 0, 0) };
                }
                let b3 = self.boost3.as_mut()?;
                let idx = b3.ladder().index_at_or_below(gpc_khz);
                let point = b3.ladder().get(idx).unwrap_or(rated);
                hop_from = Some(if current.clocks.gpc_khz < rated.clocks.gpc_khz {
                    rated_idx.min(idx)
                } else {
                    b3.ladder().index_at_or_below(current.clocks.gpc_khz).min(idx)
                });
                let event = if from_low { JOB_IDLE_LOG_BACK_FROM_LOW } else { JOB_IDLE_LOG_BACK };
                (point, Some(event), Some(idx))
            }
        };
        if matches!(step, gp10x_idle::JobIdleStep::Rated) && low_clocks.is_none() {
            unsafe { nv_rs_gp10x_job_idle_log(pci, JOB_IDLE_LOG_NO_LOW_POINT, 0, 0) };
        }
        if target != self.current {
            let mut moved = Ok(());
            if memory == gp10x_idle::JobMemoryAction::Raise {
                let why = if busy.0 && enabled {
                    (JOB_IDLE_LOG_MEM_UP, busy.1, busy.2)
                } else {
                    (JOB_IDLE_LOG_MEM_UP_SWITCHED_OFF, 0, 0)
                };
                let first = hop_from
                    .and_then(|at| self.boost3.as_ref().and_then(|b3| b3.ladder().get(at)))
                    .unwrap_or(rated);
                moved = self.transition_operating_point(io, transport, first);
                if moved.is_ok() && !self.job_idle_raise_memory(io, transport, why) {
                    if let (Some(b3), Some(at)) = (self.boost3.as_mut(), hop_from) {
                        b3.gov.rebase(at);
                    }
                    return None;
                }
            }
            if let (Some(mut at), Some(idx)) = (hop_from, idx) {
                while moved.is_ok() && at < idx {
                    let hop = self.boost3.as_ref().and_then(|b3| b3.ladder().get(at));
                    if let Some(hop) = hop.filter(|hop| *hop != self.current) {
                        moved = self.transition_operating_point(io, transport, hop);
                    }
                    at = at.saturating_add(gp10x_idle::JOB_IDLE_RESUME_HOP_BINS);
                }
            }
            let moved = moved.and_then(|()| self.transition_operating_point(io, transport, target));
            if let Err(err) = moved {
                unsafe { nv_rs_gp10x_job_idle_log(pci, JOB_IDLE_LOG_FAILED, err.0, 0) };
                if let Some(b3) = self.boost3.as_mut() {
                    b3.job_idle.step_failed();
                    if core::mem::replace(&mut b3.job_mem_lowered, false) {
                        unsafe { nv_rs_gp10x_job_idle_log(pci, JOB_IDLE_LOG_MEM_STAYS_P8, 2, 0) };
                    }
                }
                self.boost3_transition_failed(io, transport, rated, now, err);
                return None;
            }
            if let Some(event) = event {
                unsafe {
                    nv_rs_gp10x_job_idle_log(
                        pci,
                        event,
                        target.clocks.gpc_khz / 2000,
                        target.rail.target_uv / 1000,
                    )
                };
            }
            self.emit_boost3_transition(io, target, power_mw, false);
        }
        if let (Some(b3), Some(idx)) = (self.boost3.as_mut(), idx) {
            b3.gov.rebase(idx);
        }
        crate::rmapi_node::gp10x_publish_power_volt(
            pci,
            Some(self.current.rail.target_uv),
            power_mw.unwrap_or(0),
            eff_power_limit_mw,
            Some(self.current.clocks.gpc_khz / 2000),
        );
        None
    }

    fn leave_job_idle(
        &mut self,
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
        for_restore: bool,
    ) {
        let clocks_back = self.leave_job_idle_clocks(io, transport);
        let owed = self.boost3.as_ref().is_some_and(|b3| b3.job_mem_lowered);
        if owed && !for_restore && clocks_back {
            let _ = self.job_idle_raise_memory(
                io,
                transport,
                (JOB_IDLE_LOG_MEM_UP_STEP_DOWN, 0, 0),
            );
        } else if let Some(b3) = self.boost3.as_mut() {
            b3.job_mem_lowered = false;
        }
    }

    fn job_idle_lower_memory(
        &mut self,
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
    ) -> bool {
        let pci = io.aperture.guard.pci_token();
        match self.restore_mclk_p8(io, transport) {
            Ok(()) => {
                if let Some(b3) = self.boost3.as_mut() {
                    b3.job_mem_lowered = true;
                }
                unsafe { nv_rs_gp10x_job_idle_log(pci, JOB_IDLE_LOG_MEM_DOWN, 0, 0) };
                true
            }
            Err(err) => {
                unsafe { nv_rs_gp10x_job_idle_log(pci, JOB_IDLE_LOG_MEM_FAILED, err.0, 0) };
                if let Some(b3) = self.boost3.as_mut() {
                    b3.job_idle.step_failed();
                }
                false
            }
        }
    }

    fn job_idle_raise_memory(
        &mut self,
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
        why: (u32, u32, u32),
    ) -> bool {
        if let Some(b3) = self.boost3.as_mut() {
            b3.job_mem_lowered = false;
        }
        if self.mclk_p0_active {
            return true;
        }
        let pci = io.aperture.guard.pci_token();
        if self.mclk_restore_failed || self.thermal_guard.p0_denied() || transport.has_failed() {
            let denied = u32::from(self.thermal_guard.p0_denied());
            unsafe { nv_rs_gp10x_job_idle_log(pci, JOB_IDLE_LOG_MEM_STAYS_P8, denied, 0) };
            return true;
        }
        match self.raise_mclk_p0(io, transport) {
            Ok(()) => {
                unsafe { nv_rs_gp10x_job_idle_log(pci, why.0, why.1, why.2) };
                true
            }
            Err(err) => {
                unsafe { nv_rs_gp10x_job_idle_log(pci, JOB_IDLE_LOG_MEM_FAILED, err.0, 1) };
                if let Some(b3) = self.boost3.as_mut() {
                    b3.job_idle.step_failed();
                }
                false
            }
        }
    }

    fn leave_job_idle_clocks(
        &mut self,
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
    ) -> bool {
        let Some(b3) = self.boost3.as_mut() else {
            return true;
        };
        if !b3.job_idle.is_dropped() {
            return true;
        }
        let was_low = b3.job_idle.is_low();
        b3.job_idle.abandon();
        let (rated, rated_idx) = (b3.rated_point(), b3.ladder().rated_idx());
        if !was_low || !self.raised || self.current.clocks.gpc_khz >= rated.clocks.gpc_khz {
            return true;
        }
        b3.gov.rebase(rated_idx);
        let target = OperatingPoint { clocks: rated.clocks, rail: self.current.rail };
        if let Err(err) = self.transition_operating_point(io, transport, target) {
            let pci = io.aperture.guard.pci_token();
            unsafe { nv_rs_gp10x_job_idle_log(pci, JOB_IDLE_LOG_FAILED, err.0, 0) };
            if let Some(b3) = self.boost3.as_mut() {
                b3.job_idle.step_failed();
            }
            return false;
        }
        true
    }
}

impl ClockHardware {
    /// Teardown with `mclk_restore_failed` latched; see `gp10x_mclk_p0::teardown_last_resort`.
    ///
    /// The P0 -> P8 scripts are replayed only when DRAM was left at P0 by a failure that
    /// predates this teardown: `restore()` has just run them if the latch is new, and a
    /// latch without `mclk_p0_active` means SEQ2 never completed, a state SEQ3 was never
    /// observed from. `mclk_p0_active` also stays set when a restore failed after SEQ3
    /// (DRAM at P5 or P8), so the replay additionally needs the clock registers to read
    /// P0. In every case the rail moves only on a positive P8 readback.
    #[inline(never)]
    fn teardown_last_resort(
        &mut self,
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
        latched_before: bool,
    ) -> gp10x_mclk_p0::TeardownOutcome {
        let transport_failed = transport.has_failed();
        let retry_mclk = latched_before && self.mclk_p0_active;
        let fll = self.fll.bytes();
        let vid = &self.vid;
        let baseline = self.baseline;
        let active_subp0 = self.mclk_active_subp0;
        let Some(seq_buf) = self.seq_buf.as_mut() else { return gp10x_mclk_p0::TeardownOutcome::MclkRestoreFailed(INVALID_STATE); };
        let packet_buf = &mut self.packet;
        let mclk_active_flag = &mut self.mclk_p0_active;
        let mut ctx = (io, transport, seq_buf, packet_buf, mclk_active_flag);
        gp10x_mclk_p0::teardown_last_resort(
            &mut ctx,
            gp10x_mclk_p0::TeardownFlags {
                transport_failed,
                retry_mclk,
                clock_changed: &mut self.clock_changed,
                voltage_changed: &mut self.voltage_changed,
            },
            |(io, _, _, _, _)| {
                let (Ok(mux_f0), Ok(ref_coeff), Ok(ref_sdm), Ok(dram_coeff)) = (
                    io.register(0x0013_73f0),
                    io.register(0x0013_2024),
                    io.register(0x0013_2034),
                    io.register(0x0013_2004),
                ) else {
                    return false;
                };
                io.note(0x4c47_01f3, mux_f0);
                io.note(0x4c47_01f4, dram_coeff);
                gp10x_mclk_p0::mclk_reads_p0(mux_f0, ref_coeff, ref_sdm, dram_coeff)
            },
            |(io, transport, seq_buf, _, mclk_active_flag)| {
                Self::restore_mclk_p8_inner(io, transport, seq_buf, active_subp0, mclk_active_flag)
            },
            |(io, _, _, _, _)| Self::read_mclk_p8_status(io, true).is_ok(),
            |(io, transport, _, packet_buf, _)| {
                let packet: &mut [u8; gp107_clock_transition::REQUEST_BYTES] =
                    packet_buf.bytes_mut().try_into().map_err(|_| INVALID_STATE)?;
                BoardGroups::set_fll_requests(io, transport, fll, baseline, false, packet)?;
                io.note(0x4c47_01ae, 1);
                Ok(())
            },
            |(io, transport, _, packet_buf, _)| {
                BoardGroups::lower_gp102_rail(io, transport, fll, vid, baseline, packet_buf)
            },
        )
    }

    #[inline(never)]
    fn read_mclk_p8_status(io: &mut PmuIo<'_, '_>, record_notes: bool) -> Result<(), NvStatus> {
        let mux_f0 = io.register(0x0013_73f0)?;
        let ref_coeff = io.register(0x0013_2024)?;
        let ref_sdm = io.register(0x0013_2034)?;
        if record_notes {
            io.note(0x4c47_01f1, mux_f0);
            io.note(0x4c47_01f2, ref_coeff);
        }
        if gp10x_mclk_p0::mclk_reads_p8(mux_f0, ref_coeff, ref_sdm) {
            Ok(())
        } else {
            Err(INVALID_STATE)
        }
    }

    /// Confirms saved FLL requests, regulator VID, and (on GP102) safe P8 MCLK by BAR0
    /// readback without issuing any PMU command.
    #[inline(never)]
    fn verify_baseline_readback(&self, io: &mut PmuIo<'_, '_>) -> Result<(), NvStatus> {
        let at_baseline =
            BoardGroups::verify_fll(io, self.fll.bytes(), self.baseline.clocks, self.gp102);
        match (at_baseline, self.idle.point()) {
            (Err(_), Some(idle)) if self.idle.is_low() => {
                BoardGroups::verify_fll(io, self.fll.bytes(), idle, self.gp102)?
            }
            (result, _) => result?,
        }
        let uv = self.baseline.rail.target_uv;
        let duty = self.vid.expected_duty(uv)?;
        if BoardGroups::read_vid(io, &self.vid)? != (duty, uv) {
            return Err(INVALID_STATE);
        }
        if self.gp102 {
            Self::read_mclk_p8_status(io, false)?;
        }
        Ok(())
    }

    #[inline(never)]
    fn read_mclk_counter_khz(io: &mut PmuIo<'_, '_>) -> Result<u32, NvStatus> {
        // nvgpu gp106/clk_gp106.c@1ae0167:146-225 (dramdiv4_rec_clk1 * 4)
        const CFG: u32 = 0x0013_2128;
        const CNT: u32 = 0x0013_212c;
        let save = io.register(CFG)?;
        let raw: Result<u32, NvStatus> = (|| {
            io.write_register(CFG, 0x0100_0000)?;
            let _ = io.register(CFG)?;
            for _ in 0..50 {
                unsafe { nv_rs_os_busy_us(20) };
                if io.register(CNT)? == 0 {
                    break;
                }
            }
            io.write_register(CFG, 0x3011_6978)?;
            let _ = io.register(CFG)?;
            unsafe { nv_rs_os_busy_us(1200) };
            io.register(CNT)
        })();
        // The saved configuration goes back on every exit, a failed sample included. A
        // restore that cannot be written, or that reads back a different word, is noted
        // and nothing more: the sample stands and a diagnostic never fails or latches
        // the transition it describes.
        let _ = io.write_register(CFG, 0x0100_0000);
        let _ = io.register(CFG);
        match io.write_register(CFG, save).and_then(|()| io.register(CFG)) {
            Err(status) => io.note(0x4c47_01f5, status.0),
            Ok(readback) => {
                if let Some(noted) = gp10x_mclk_p0::mclk_counter_cfg_mismatch(save, readback) {
                    io.note(0x4c47_01f5, noted);
                }
            }
        }
        Ok(raw?.saturating_mul(4))
    }

    /// Diagnostic only: a snapshot that cannot be read is noted and never fails, aborts
    /// or latches the MCLK transition it describes. It is not read-only: the frequency
    /// sample arms the `0x132128` counter and puts its configuration back.
    #[inline(never)]
    fn log_mclk_snapshot(io: &mut PmuIo<'_, '_>, tag: u32) {
        io.note(0x4c47_01d0, tag);
        if let Err(err) = Self::read_mclk_snapshot(io) {
            io.note(0x4c47_01ee, err.0);
        }
    }

    #[inline(never)]
    fn read_mclk_snapshot(io: &mut PmuIo<'_, '_>) -> Result<(), NvStatus> {
        let cnt = Self::read_mclk_counter_khz(io)?;
        io.note(0x4c47_01d1, cnt);
        let r24 = io.register(0x0013_2024)?;
        let r00 = io.register(0x0013_2000)?;
        let r04 = io.register(0x0013_2004)?;
        let f0 = io.register(0x0013_73f0)?;
        let f4 = io.register(0x0013_73f4)?;
        let r90 = io.register(0x0013_7390)?;
        let d638 = io.register(0x0000_d638)?;
        io.note(0x4c47_01d2, r24);
        io.note(0x4c47_01d4, r00);
        io.note(0x4c47_01d5, r04);
        io.note(0x4c47_01d6, (f0 & 0xffff) | ((f4 & 0xffff) << 16));
        io.note(0x4c47_01d7, r90);
        io.note(0x4c47_01d8, d638);
        let mut st_pack = 0u32;
        for fbp in 0..gp10x_mclk_p0::FBP_COUNT {
            let st = io.register(0x0090_0974 + (fbp as u32) * gp10x_mclk_p0::FBP_STRIDE)?;
            st_pack |= (st & 0xf) << (fbp * 4);
        }
        io.note(0x4c47_01ea, st_pack);
        Ok(())
    }

    #[inline(never)]
    fn log_mclk_restore_fault(io: &mut PmuIo<'_, '_>) {
        io.note(0x4c47_01e0, 0xdead);
        for &(note, reg) in &MCLK_RESTORE_FAULT_REGISTERS {
            if let Ok(v) = io.register(reg) {
                io.note(note, v);
            }
        }
        let mut st_pack = 0u32;
        for fbp in 0..gp10x_mclk_p0::FBP_COUNT {
            if let Ok(st) = io.register(0x0090_0974 + (fbp as u32) * gp10x_mclk_p0::FBP_STRIDE) {
                st_pack |= (st & 0xf) << (fbp * 4);
            }
        }
        io.note(0x4c47_01ea, st_pack);
    }

    /// Scope guard of the MCLK switch: reads only. A failed read of any of the
    /// five probe words is `IO_ERROR` and is not cached; a readable layout
    /// outside the traced scope is `NOT_SUPPORTED`. Host tests cover
    /// `gp10x_mclk_p0::mclk_probe_scope`.
    #[inline(never)]
    fn verify_gp102_strap0(io: &mut PmuIo<'_, '_>) -> Result<u8, NvStatus> {
        let probe = gp10x_mclk_p0::ScopeProbe {
            boot0: io.register(0x0000_0000)?,
            pci_id: io.register(gp10x_mclk_p0::PCI_CONFIG_MIRROR)?,
            strap: io.register(0x0010_1000)?,
            fbp_count: io.register(0x0002_2438)?,
            fuse_subp0: io.register(0x0002_1c00)?,
        };
        match gp10x_mclk_p0::mclk_probe_scope(&probe) {
            Err(_) => {
                // Not a refusal of the board: the caller propagates it and asks again later.
                if let Some(word) = probe.failed_word() {
                    io.note(0x4c47_01ef, word);
                }
                Err(IO_ERROR)
            }
            Ok(None) => {
                // The refused identity, so a log shows which term of the guard said no.
                io.note(0x4c47_01eb, probe.pci_id);
                io.note(0x4c47_01ec, (probe.boot0 >> 20) | ((probe.strap & 0x3c) << 14));
                io.note(0x4c47_01ed, probe.fuse_subp0);
                Err(NvStatus::NOT_SUPPORTED)
            }
            Ok(Some(active_subp0)) => {
                io.note(0x4c47_01d3, u32::from(active_subp0) | ((probe.fuse_subp0 & 0xff) << 8));
                Ok(active_subp0)
            }
        }
    }

    #[inline(never)]
    fn write_seq_words_in(
        seq_buf: &mut ImageBuffer,
        build: impl FnOnce(&mut [u32]) -> Option<usize>,
    ) -> Result<usize, NvStatus> {
        let bytes = seq_buf.bytes_mut();
        let words_cap = bytes.len() / 4;
        if !bytes.as_ptr().cast::<u32>().is_aligned() {
            return Err(INVALID_STATE);
        }
        // Safety: the pointer is aligned for u32 (checked above; ImageBuffer is a page-aligned
        // kernel allocation), `words_cap * 4` bytes lie inside the exclusively borrowed buffer,
        // and every bit pattern is a valid u32.
        let words = unsafe {
            core::slice::from_raw_parts_mut(bytes.as_mut_ptr().cast::<u32>(), words_cap)
        };
        build(words).ok_or(INVALID_STATE)
    }

    #[inline(never)]
    fn write_seq_words(
        &mut self,
        build: impl FnOnce(&mut [u32]) -> Option<usize>,
    ) -> Result<usize, NvStatus> {
        Self::write_seq_words_in(self.seq_buf.as_mut().ok_or(INVALID_STATE)?, build)
    }

    #[inline(never)]
    fn run_seq_words_in(
        seq_buf: &ImageBuffer,
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
        word_count: usize,
        sequence: u32,
    ) -> Result<NvStatus, NvStatus> {
        use pmu_fbq::Io;
        if transport.has_failed() {
            return Err(INVALID_STATE);
        }
        let byte_len = word_count * 4;
        if byte_len == 0 || byte_len > gp10x_mclk_p0::SEQ_MAX_BYTES {
            return Err(INVALID_STATE);
        }
        let bytes = &seq_buf.bytes()[..byte_len];
        io.surface_write(gp10x_mclk_p0::SEQ_SURFACE_OFFSET, bytes)?;
        let mut rpc = gp10x_mclk_p0::build_seq_rpc(byte_len as u32);
        io.note(0x4c47_0205, (sequence << 16) | byte_len as u32);
        let res = transport.execute_on(io, pmu_fbq::Queue::High, &mut rpc);
        io.note(0x4c47_0206, (sequence << 16) | res.unwrap_or_else(|status| status).0);
        let packed = u32::from(rpc[5]) | (u32::from(rpc[4]) << 8) | ((byte_len as u32) << 16);
        io.note(0x4c47_01dc, packed);
        let status = res?;
        if status != NvStatus::OK {
            return Err(status);
        }
        Ok(status)
    }

    #[inline(never)]
    fn run_seq_words(
        &mut self,
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
        word_count: usize,
        sequence: u32,
    ) -> Result<NvStatus, NvStatus> {
        if self.mclk_restore_failed || transport.has_failed() {
            return Err(INVALID_STATE);
        }
        Self::run_seq_words_in(self.seq_buf.as_ref().ok_or(INVALID_STATE)?, io, transport, word_count, sequence)
    }

    #[inline(never)]
    fn write_fbpa_050_all(io: &mut PmuIo<'_, '_>, high_speed: bool) -> Result<(), NvStatus> {
        for fbp in 0..gp10x_mclk_p0::FBP_COUNT {
            let reg = gp10x_mclk_p0::FBPA_050_BASE + (fbp as u32) * gp10x_mclk_p0::FBP_STRIDE;
            let cur = io.register_checked(reg)?;
            io.write_register(reg, gp10x_mclk_p0::fbpa_050_rmw(cur, high_speed))?;
        }
        Ok(())
    }

    #[inline(never)]
    fn write_pairs(io: &mut PmuIo<'_, '_>, pairs: &[(u32, u32)]) -> Result<(), NvStatus> {
        for &(reg, val) in pairs {
            io.write_register(reg, val)?;
        }
        Ok(())
    }

    /// Scope of the MCLK switch, cached after the first conclusive answer. `Ok(false)` is a
    /// board outside the observed scope; nothing has been written and nothing is latched.
    #[inline(never)]
    fn mclk_in_scope(&mut self, io: &mut PmuIo<'_, '_>) -> Result<bool, NvStatus> {
        if !self.mclk_scope_checked {
            let scope = gp10x_mclk_p0::mclk_scope_decision(Self::verify_gp102_strap0(io))?;
            if let Some(active_subp0) = scope {
                self.mclk_active_subp0 = active_subp0;
            }
            self.mclk_supported = scope.is_some();
            self.mclk_scope_checked = true;
        }
        Ok(self.mclk_supported)
    }

    #[inline(never)]
    fn init_mclk_once(
        &mut self,
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
    ) -> Result<(), NvStatus> {
        if self.mclk_restore_failed || transport.has_failed() {
            return Err(INVALID_STATE);
        }
        if self.mclk_init_done {
            return Ok(());
        }
        if !self.mclk_in_scope(io)? {
            return Err(NvStatus::NOT_SUPPORTED);
        }
        let active_subp0 = self.mclk_active_subp0;
        self.mclk_touched = true;
        // Phase A: cold-boot THERM/FBPA CG/LTC init (L445543, L445584, L445593, L445626-445627)
        // and FBIO delay/shadow bank preload (L445633-445842).
        // Evidence class: original-driver mmiotrace observation
        // (reports/original-mmiotrace-gp102-mclk-p0/mmiotrace.txt).
        Self::write_pairs(io, &gp10x_mclk_p0::FBPA_CG_INIT)?;
        Self::write_pairs(io, &gp10x_mclk_p0::FBIO_SHADOW_BANK_INIT)?;
        // Phase B: training pattern RAM + initial P8 calibration (0x137300=0x20000103 at L866647).
        // Evidence class: original-driver mmiotrace observation
        // (reports/original-mmiotrace-gp102-mclk-p0/mmiotrace.txt:865556-868371).
        Self::write_fbpa_050_all(io, false)?;
        Self::write_pairs(io, &gp10x_mclk_p0::FBPA_04XX_SAFE)?;
        for idx in 0..gp10x_mclk_p0::PATTERN_ENTRIES {
            let writes = gp10x_mclk_p0::pattern_ram_writes(idx).ok_or(INVALID_STATE)?;
            Self::write_pairs(io, &writes)?;
        }
        io.write_register(0x0013_7300, 0x2000_0103)?;
        let n1 = self.write_seq_words(|w| gp10x_mclk_p0::build_seq1_init_p8(active_subp0, w))?;
        self.run_seq_words(io, transport, n1, 1)?;
        Self::write_pairs(io, &gp10x_mclk_p0::FBPA_04XX_SAFE)?;
        Self::write_fbpa_050_all(io, false)?;
        self.mclk_init_done = true;
        Ok(())
    }

    #[inline(never)]
    fn raise_mclk_p0(
        &mut self,
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
    ) -> Result<(), NvStatus> {
        if self.mclk_restore_failed || transport.has_failed() {
            return Err(INVALID_STATE);
        }
        if self.mclk_p0_active {
            return Ok(());
        }
        self.mclk_touched = false;
        let res: Result<(), NvStatus> = (|| {
            self.init_mclk_once(io, transport)?;
            let active_subp0 = self.mclk_active_subp0;
            self.mclk_touched = true;
            // Phase C: P8 (405 MHz) -> P0 (5508 MHz) (0x132000=0x98010000 at L874408, 0x137300 at L874465).
            // Evidence class: original-driver mmiotrace observation
            // (reports/original-mmiotrace-gp102-mclk-p0/mmiotrace.txt:873062-875620).
            Self::write_fbpa_050_all(io, false)?;
            Self::write_pairs(io, &gp10x_mclk_p0::FBPA_04XX_SAFE)?;
            io.write_register(0x0013_2000, 0x9801_0000)?;
            io.write_register(0x0013_7300, 0x2000_0103)?;
            let dram_coeff = io.register_checked(0x0013_2004)?;
            let pad_b00 = io.register_checked(0x009a_0b00)?;
            let pad_b08 = io.register_checked(0x009a_0b08)?;
            let pad_b18 = io.register_checked(0x009a_0b18)?;
            let mrs14 = io.register_checked(0x009a_035c)?;
            io.note(0x4c47_01d5, dram_coeff);
            io.note(0x4c47_01d9, pad_b08);
            io.note(0x4c47_01da, pad_b18);
            let n2 = self.write_seq_words(|w| {
                gp10x_mclk_p0::build_seq2_p8_to_p0(
                    active_subp0,
                    pad_b00,
                    pad_b08,
                    pad_b18,
                    dram_coeff,
                    mrs14,
                    w,
                )
            })?;
            self.run_seq_words(io, transport, n2, 2)?;
            self.mclk_p0_active = true;
            // Verify per-FBP GDDR5X training status straight after SEQ2, before any further
            // write (0x900974 + fbp*0x4000 == 0 on active subpartitions; Evidence class:
            // original-driver mmiotrace observation L875199, ahead of the host post-writes
            // at L875609-875610).
            for fbp in 0..gp10x_mclk_p0::FBP_COUNT {
                let mask = gp10x_mclk_p0::training_status_mask(active_subp0, fbp);
                let st = io.register_checked(0x0090_0974 + (fbp as u32) * gp10x_mclk_p0::FBP_STRIDE)?;
                if !gp10x_mclk_p0::training_passed(st, mask)? {
                    io.note(0x4c47_01df, 0x4000_0000 | ((fbp as u32) << 8) | (st & 0xff));
                    Self::log_mclk_snapshot(io, 0x0302);
                    return Err(INVALID_STATE);
                }
            }
            Self::write_pairs(io, &gp10x_mclk_p0::FBPA_04XX_P0)?;
            Self::write_fbpa_050_all(io, true)?;
            Self::log_mclk_snapshot(io, 0x0302);
            Ok(())
        })();
        if let Err(err) = res {
            io.note(0x4c47_01df, err.0);
        }
        // Fail closed only when DRAM state may have changed: a refusal or read error before
        // the first FBPA/FBIO/SEQ write leaves memory at P8 and the boost restorable.
        gp10x_mclk_p0::settle_mclk_operation(self.mclk_touched, &mut self.mclk_restore_failed, res)
    }

    #[inline(never)]
    fn restore_mclk_p8_inner(
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
        seq_buf: &mut ImageBuffer,
        active_subp0: u8,
        mclk_p0_active: &mut bool,
    ) -> Result<(), NvStatus> {
        if transport.has_failed() {
            return Err(INVALID_STATE);
        }
        if !*mclk_p0_active {
            return Ok(());
        }
        let res: Result<(), NvStatus> = (|| {
            // Phase D1: P0 (5508 MHz) -> P5 (810 MHz) (0x137300 at L1044177).
            // Evidence class: original-driver mmiotrace observation
            // (reports/original-mmiotrace-gp102-mclk-p0/mmiotrace.txt:1044065-1050081).
            Self::write_fbpa_050_all(io, false)?;
            Self::write_pairs(io, &gp10x_mclk_p0::FBPA_04XX_SAFE)?;
            io.write_register(0x0013_7300, 0x2000_0103)?;
            let pad_b08 = io.register_checked(0x009a_0b08)?;
            let pad_b18 = io.register_checked(0x009a_0b18)?;
            let n3 = Self::write_seq_words_in(seq_buf, |w| {
                gp10x_mclk_p0::build_seq3_p0_to_p5(active_subp0, pad_b08, pad_b18, w)
            })?;
            Self::run_seq_words_in(seq_buf, io, transport, n3, 3)?;
            Self::write_pairs(io, &gp10x_mclk_p0::FBPA_04XX_P5)?;
            Self::write_fbpa_050_all(io, true)?;
            Self::log_mclk_snapshot(io, 0x0303);

            // Phase D2: P5 (810 MHz) -> P8 (405 MHz) (0x137300 at L1083593).
            // Evidence class: original-driver mmiotrace observation
            // (reports/original-mmiotrace-gp102-mclk-p0/mmiotrace.txt:1083449-1087563).
            Self::write_fbpa_050_all(io, false)?;
            Self::write_pairs(io, &gp10x_mclk_p0::FBPA_04XX_SAFE)?;
            io.write_register(0x0013_7300, 0x2000_0103)?;
            let n4 = Self::write_seq_words_in(seq_buf, |w| {
                gp10x_mclk_p0::build_seq4_p5_to_p8(active_subp0, w)
            })?;
            Self::run_seq_words_in(seq_buf, io, transport, n4, 4)?;
            Self::write_pairs(io, &gp10x_mclk_p0::FBPA_04XX_SAFE)?;
            Self::write_fbpa_050_all(io, false)?;
            *mclk_p0_active = false;
            Self::log_mclk_snapshot(io, 0x0304);
            Ok(())
        })();
        if let Err(err) = res {
            io.note(0x4c47_01df, err.0 | 0x8000_0000);
            Self::log_mclk_restore_fault(io);
        }
        res
    }

    #[inline(never)]
    fn restore_mclk_p8(
        &mut self,
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
    ) -> Result<(), NvStatus> {
        if self.mclk_restore_failed || transport.has_failed() {
            return Err(INVALID_STATE);
        }
        let res = Self::restore_mclk_p8_inner(
            io,
            transport,
            self.seq_buf.as_mut().ok_or(INVALID_STATE)?,
            self.mclk_active_subp0,
            &mut self.mclk_p0_active,
        );
        if res.is_err() {
            self.mclk_restore_failed = true;
        }
        res
    }

    /// Samples the die temperature once a second and acts on a trip. It keeps sampling with
    /// an MCLK failure latched or the PMU transport dead: the step-down or restore is then
    /// refused, and `ThermalGuard::settle` turns that into a retirement request.
    #[inline(never)]
    fn service_thermal_guard(
        &mut self,
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
    ) {
        let active = gp10x_mclk_p0::thermal_guard_wanted(gp10x_mclk_p0::ThermalGuardDemand {
            mclk_mode_set: unsafe { nv_rs_gp10x_mclk_p0() } != 0,
            boost3_set: unsafe { nv_rs_gp10x_boost3() } != 0,
            mclk_p0_active: self.mclk_p0_active,
            boost3_present: self.boost3.is_some(),
            mclk_restore_failed: self.mclk_restore_failed,
            p0_denied: self.thermal_guard.p0_denied(),
            raised: self.raised,
            clock_changed: self.clock_changed,
            voltage_changed: self.voltage_changed,
        });
        if !active || self.thermal_guard.is_latched() {
            return;
        }
        let now = io.clock.monotonic_ns();
        if self.thermal_last_sample_ns != 0
            && now.wrapping_sub(self.thermal_last_sample_ns)
                < gp10x_mclk_p0::THERMAL_SAMPLE_INTERVAL_NS
        {
            return;
        }
        self.thermal_last_sample_ns = now;
        let temp_c = io
            .register(gp10x_mclk_p0::GP100_THERM_SENSOR_REG)
            .ok()
            .and_then(gp10x_mclk_p0::decode_gp100_temp_c);
        let trip_override_c = unsafe { nv_rs_gp10x_thermal_trip_c() };
        let action = self.thermal_guard.sample(
            temp_c,
            self.mclk_p0_active || self.boost3_above_rated(),
            self.mclk_restore_failed,
            trip_override_c,
        );
        let acted = match action {
            gp10x_mclk_p0::ThermalAction::None => Ok(()),
            gp10x_mclk_p0::ThermalAction::StepDownMclkP8 => {
                io.note(0x4c47_0240, temp_c.unwrap_or(0));
                let stepped = self.step_down_boost3_to_rated(io, transport);
                let restored = self
                    .restore_mclk_p8(io, transport)
                    .inspect_err(|err| io.note(0x4c47_0243, err.0));
                stepped.and(restored)
            }
            gp10x_mclk_p0::ThermalAction::HardLatch => {
                io.aperture.guard.latch_gp10x_thermal_hard();
                io.note(0x4c47_0242, temp_c.unwrap_or(0xffff));
                self.restore(io, transport)
                    .inspect_err(|err| io.note(0x4c47_0244, err.0))
            }
            gp10x_mclk_p0::ThermalAction::CooldownCleared => {
                io.note(0x4c47_0241, temp_c.unwrap_or(0));
                Ok(())
            }
        };
        if self.thermal_guard.settle(action, acted, self.at_baseline()) {
            io.note(0x4c47_0245, temp_c.unwrap_or(0xffff));
        }
    }

    fn service_mclk_p0(
        &mut self,
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
        mode: u32,
    ) -> Result<(), NvStatus> {
        if self.mclk_restore_failed || self.thermal_guard.is_latched() || transport.has_failed() {
            return Err(INVALID_STATE);
        }
        self.mclk_touched = false;
        let res = match mode {
            0 => self.restore_mclk_p8(io, transport),
            1 => self.probe_mclk_seq(io, transport),
            // Gate 2 (Probe 2): FBIO shadow bank init + pattern RAM + SEQ1_init at 405 MHz.
            2 => self.init_mclk_once(io, transport)
                .map(|()| Self::log_mclk_snapshot(io, 0x0201)),
            // Mode 3 activates P0 automatically during CUDA boost (ClockHardware::raise).
            3 => self.mclk_in_scope(io).and_then(|supported| {
                if supported {
                    Self::log_mclk_snapshot(io, 0x0300);
                    Ok(())
                } else {
                    Err(NvStatus::NOT_SUPPORTED)
                }
            }),
            _ => Err(NvStatus::INVALID_ARGUMENT),
        };
        if let Err(err) = res {
            io.note(0x4c47_01df, err.0 | (mode << 24));
        }
        // Modes 1 and 2 write FBPA/FBIO state and run SEQ scripts: once they have, a failure
        // leaves DRAM in an unknown state and must refuse every later transition too.
        gp10x_mclk_p0::settle_mclk_operation(self.mclk_touched, &mut self.mclk_restore_failed, res)
    }

    /// Gate 1 (Probe 1): state dump + no-op/FB_STOP PMU SEQ probe. It changes no memory
    /// clock, but it is not read-only: the dump arms and restores the `0x132128` frequency
    /// counter, and the second script pauses and resumes the framebuffer.
    #[inline(never)]
    fn probe_mclk_seq(
        &mut self,
        io: &mut PmuIo<'_, '_>,
        transport: &mut pmu_fbq::Transport,
    ) -> Result<(), NvStatus> {
        if !self.mclk_in_scope(io)? {
            return Err(NvStatus::NOT_SUPPORTED);
        }
        Self::log_mclk_snapshot(io, 0x0100);
        let b08 = io.register(0x009a_0b08)?;
        let b18 = io.register(0x009a_0b18)?;
        let r050 = io.register(0x0090_0050)?;
        let r9a00 = io.register(0x009a_0000)?;
        let r9a280 = io.register(0x009a_0280)?;
        io.note(0x4c47_01d9, b08);
        io.note(0x4c47_01da, b18);
        io.note(0x4c47_01db, r050);
        io.note(0x4c47_01dd, r9a00);
        io.note(0x4c47_01de, r9a280);
        let n_exit = self.write_seq_words(gp10x_mclk_p0::build_probe_exit)?;
        self.mclk_touched = true;
        self.run_seq_words(io, transport, n_exit, 16)?;
        let n_fb = self.write_seq_words(gp10x_mclk_p0::build_probe_fb_stop)?;
        self.run_seq_words(io, transport, n_fb, 17)?;
        Self::log_mclk_snapshot(io, 0x0101);
        Ok(())
    }
}

struct RuntimeClockPolicy<'a, 'io, 'regs> {
    io: &'a mut PmuIo<'io, 'regs>,
    transport: &'a mut pmu_fbq::Transport,
    hardware: &'a mut ClockHardware,
}

impl gp107_boost::Policy for RuntimeClockPolicy<'_, '_, '_> {
    fn admit_cuda(&mut self) -> Result<gp107_boost::Admission, NvStatus> {
        // The supported GP107 policy exposes one board-derived boost point.
        Ok(gp107_boost::Admission {
            cuda_selector: 0x13,
            highest_target: self.hardware.highest_target,
        })
    }

    fn acquire_cuda(&mut self, _target: u32) -> Result<(), NvStatus> {
        self.hardware
            .raise(self.io, self.transport)
            .map_err(gp107_boost::DemandError::status)
    }

    fn update_demand(
        &mut self,
        demand: gp107_boost::Demand,
    ) -> Result<(), gp107_boost::DemandError> {
        if demand.highest_target.is_some() {
            self.hardware.raise(self.io, self.transport)
        } else {
            let res = self
                .hardware
                .restore(self.io, self.transport)
                .map_err(|status| {
                    let status = if self.hardware.has_pending_rollback()
                        && !self.hardware.can_retry_rollback(self.transport)
                    {
                        gp107_boost::RESET_REQUIRED
                    } else {
                        status
                    };
                    gp107_boost::DemandError::Unverified(status)
                });
            if res.is_ok() {
                self.hardware.clear_boost3_session_latch();
            }
            res
        }
    }
}

struct PmuIo<'a, 'b> {
    aperture: &'a mut Aperture<'b>,
    framebuffer: Framebuffer,
    tables: &'a [u8],
    saved_gating: [u32; GATING_REGISTERS.len()],
    clock: LinuxClock,
}

impl PmuIo<'_, '_> {
    fn note(&self, stage: u32, value: u32) {
        unsafe { nv_rs_bringup_note(self.aperture.guard.pci_token(), stage, value) }
    }

    fn log_fan_dry_run(
        &self, pci_id: u32, pwm_cfg0: u32, therm_ref: u32, class_id: u8, surface_offset: u32,
        bytes: &[u8],
    ) {
        unsafe {
            nv_rs_fan_dry_run_log(
                self.aperture.guard.pci_token(),
                pci_id,
                pwm_cfg0,
                therm_ref,
                class_id,
                surface_offset,
                bytes.as_ptr(),
                bytes.len(),
            );
        }
    }

    fn log_fan_curve_effective(&self, dry_run: bool, info: &gp10x_fan::FanCurveInfo) {
        unsafe {
            nv_rs_fan_curve_effective_log(
                self.aperture.guard.pci_token(),
                dry_run,
                info as *const _,
            );
        }
    }

    fn register(&mut self, offset: u32) -> Result<u32, NvStatus> {
        self.aperture.guard.read(offset).map_err(|_| IO_ERROR)
    }

    /// `register`, then refuse a PRI-error or all-ones word (`gp10x_mclk_p0::checked_sample`).
    fn register_checked(&mut self, offset: u32) -> Result<u32, NvStatus> {
        gp10x_mclk_p0::checked_sample(self.register(offset)?)
    }

    fn write_register(&mut self, offset: u32, value: u32) -> Result<(), NvStatus> {
        self.aperture
            .guard
            .write(offset, value)
            .map_err(|_| IO_ERROR)
    }

    fn now(&mut self) -> Result<u64, NvStatus> {
        Ok(self.clock.monotonic_ns())
    }

    fn timeout(&mut self, started: u64) -> Result<NvStatus, NvStatus> {
        if self.clock.monotonic_ns().wrapping_sub(started) >= DEADLINE_NS {
            Ok(pmu_ls_start::TIMEOUT)
        } else {
            Ok(NvStatus::OK)
        }
    }

    fn stop(&mut self, transport: &mut pmu_fbq::Transport, reset: bool) -> Result<(), NvStatus> {
        let detached = transport.is_ready()
            && !transport.has_failed()
            && !reset
            && self.detach(transport).is_ok();
        if !detached {
            self.stop_partial_start()?;
        }
        for (register, value) in GATING_REGISTERS.into_iter().zip(self.saved_gating) {
            self.write_register(register, value)?;
            if self.register(register)? != value {
                return Err(IO_ERROR);
            }
        }
        Ok(())
    }

    #[inline(never)]
    fn register_acr_region(&mut self, transport: &mut pmu_fbq::Transport) -> Result<(), NvStatus> {
        // _nv016743rm registers the WPR header at region 1, offset 0
        // before its first Falcon bootstrap request.
        let status = transport.register_region(self, (1, 0))?;
        self.note(0x4c47_0185, status.0);
        if status == NvStatus::OK {
            Ok(())
        } else {
            Err(status)
        }
    }

    #[inline(never)]
    fn bootstrap_sec2(&mut self, transport: &mut pmu_fbq::Transport) -> Result<(), NvStatus> {
        // _nv016743rm uses function 2 with reset set after registering the
        // signed WPR. The ACR owner resets SEC2 during rollback.
        let mut request = pmu_fbq::bootstrap_request(pmu_fbq::FALCON_SEC2, true);
        let status = transport.execute(self, &mut request)?;
        self.note(0x4c47_0186, status.0);
        if status != NvStatus::OK {
            return Err(status);
        }
        let cpuctl = self.register(SEC2 + 0x100)?;
        let sctl = self.register(SEC2 + 0x240)?;
        self.note(0x4c47_0187, cpuctl);
        self.note(0x4c47_0188, sctl);
        if sctl & 3 != 1 {
            return Err(INVALID_STATE);
        }
        Ok(())
    }

    #[inline(never)]
    fn wait_for_ltc_slices(&mut self) -> Result<(), NvStatus> {
        use nv_rs_core::gpu::pmu_level::{
            LTC_BASE, LTC_BROADCAST, LTC_COMMAND, LTC_COUNT, LTC_OBJECTS, LTC_SLICES,
            LTC_SLICE_STATUS, LTC_SLICE_STRIDE, LTC_STRIDE,
        };
        use super::{read_pri_status, wait_register};

        let guard = &mut *self.aperture.guard;
        let count = read_pri_status(guard, LTC_COUNT).map_err(|_| IO_ERROR)? & 0x1f;
        if count == 0 || count > LTC_OBJECTS {
            return Err(INVALID_STATE);
        }
        const CLEAN: u32 = 1;
        guard.write(LTC_BROADCAST + LTC_COMMAND, CLEAN).map_err(|_| IO_ERROR)?;
        for ltc in 0..count {
            let base = LTC_BASE + ltc * LTC_STRIDE;
            let slices = read_pri_status(guard, base + LTC_SLICES).map_err(|_| IO_ERROR)? >> 28;
            for slice in 0..slices {
                wait_register(guard, base + LTC_SLICE_STATUS + slice * LTC_SLICE_STRIDE,
                    |value| value & CLEAN == 0)
                    .map_err(|error| if error == -110 { pmu_ls_start::TIMEOUT } else { IO_ERROR })?;
            }
        }
        Ok(())
    }

    #[inline(never)]
    fn detach(&mut self, transport: &mut pmu_fbq::Transport) -> Result<(), NvStatus> {
        // The session owns the framebuffer range. Leave
        // the firmware transport available until it acknowledges detach.
        self.flush_instance()?;
        // GP107 selects gp102_ltc, which uses gf100_ltc_flush in Nouveau.
        self.write_register(LTC_FLUSH, 1)?;
        super::wait_register(self.aperture.guard, LTC_FLUSH, |value| value & 3 == 0).map_err(
            |error| {
                if error == -110 {
                    pmu_ls_start::TIMEOUT
                } else {
                    IO_ERROR
                }
            },
        )?;
        self.wait_for_ltc_slices()?;
        if !pmu_unload::detach(self, transport)? {
            return Err(INVALID_STATE);
        }
        self.note(0x4c47_0182, 1);
        self.write_register(pmu_ls_start::IRQMCLR, pmu_unload::MESSAGE_INTERRUPT)?;
        // The firmware can still be retiring its last access after sending
        // the detach event. Keep its mapping until both checks settle.
        for (register, mask) in [
            (pmu_irq_service::IRQMASK, pmu_unload::MESSAGE_INTERRUPT),
            (pmu_ls_start::IDLESTATE, 0xffff),
        ] {
            super::wait_register(self.aperture.guard, register, |value| value & mask == 0)
                .map_err(|error| {
                    if error == -110 {
                        pmu_ls_start::TIMEOUT
                    } else {
                        IO_ERROR
                    }
                })?;
        }
        let status = pmu_ls_start::unbind(
            self,
            &pmu_ls_start::UnbindInputs {
                gpu_917: false,
                gpu_918: 0,
                gpu_926: false,
                falcon_3af: false,
                mode: 1,
            },
        )?;
        if status != NvStatus::OK {
            return Err(status);
        }
        if self.register(pmu_ls_start::REG_10A050)? != 0 {
            return Err(INVALID_STATE);
        }
        self.note(0x4c47_0183, 1);
        Ok(())
    }

    fn stop_partial_start(&mut self) -> Result<(), NvStatus> {
        // The session owns the Falcon. Mask host delivery and reset while
        // every address the Falcon could reach remains reserved.
        let masked = self.write_register(pmu_ls_start::IRQMCLR, pmu_ls_start::IRQMCLR_ALL);
        let reset = reset_falcon(self.aperture.guard, PMU).map_err(|error| {
            if error == -110 {
                pmu_ls_start::TIMEOUT
            } else {
                IO_ERROR
            }
        });
        masked.and(reset)?;
        self.write_register(pmu_ls_start::IRQMCLR, pmu_ls_start::IRQMCLR_ALL)?;
        let irq_mask = super::read_pri_status(self.aperture.guard, pmu_irq_service::IRQMASK)
            .map_err(|_| IO_ERROR)?;
        let idle = super::read_pri_status(self.aperture.guard, pmu_ls_start::IDLESTATE)
            .map_err(|_| IO_ERROR)?;
        if irq_mask & pmu_ls_start::IRQMCLR_ALL != 0 || idle & 0xffff != 0 {
            return Err(INVALID_STATE);
        }
        Ok(())
    }

    fn flush_instance(&mut self) -> Result<(), NvStatus> {
        // Drain CPU writes through PRAMIN before asking the GPU to flush its
        // bus. NVIDIA's _nv052304rm also flushes the GPU bus before binding the
        // PMU instance, so the Falcon sees the published framebuffer words.
        fence(Ordering::SeqCst);
        self.aperture
            .read(self.framebuffer.instance + 0x200)
            .map_err(|_| IO_ERROR)?;
        self.write_register(BUS_FLUSH, 1)?;
        super::wait_register(self.aperture.guard, BUS_FLUSH, |value| value & 3 == 0).map_err(
            |error| {
                if error == -110 {
                    pmu_ls_start::TIMEOUT
                } else {
                    IO_ERROR
                }
            },
        )?;
        Ok(())
    }
}

impl nv_rs_core::gpu::registers::RegisterIo for PmuIo<'_, '_> {
    fn read32(&mut self, offset: u32) -> Result<u32, NvStatus> {
        self.register(offset)
    }

    fn write32(&mut self, offset: u32, value: u32) -> Result<(), NvStatus> {
        self.write_register(offset, value)
    }
}

impl gr_level::FuseDiagnostics for PmuIo<'_, '_> {
    fn jtag_asserted(&mut self) -> Result<(), NvStatus> {
        self.note(0x4c47_00d9, 1);
        Ok(())
    }
}

impl pmu_ls_start::Io for PmuIo<'_, '_> {
    type Timeout = u64;

    fn read32(&mut self, offset: u32) -> Result<u32, NvStatus> {
        self.register(offset)
    }

    fn write32(&mut self, offset: u32, value: u32) -> Result<(), NvStatus> {
        self.write_register(offset, value)
    }

    fn timeout_start(&mut self) -> Result<Self::Timeout, NvStatus> {
        self.now()
    }

    fn timeout_check(&mut self, started: &mut u64, _line: u32) -> Result<NvStatus, NvStatus> {
        self.timeout(*started)
    }

    fn gpu_section(&mut self, _begin: bool) -> Result<(), NvStatus> {
        // The caller holds the register lease throughout the operation.
        Ok(())
    }

    fn feature_state(&mut self, feature: u32, engine: u32) -> Result<u32, NvStatus> {
        if engine != pmu_ls_start::PMU_ENGINE {
            return Err(NvStatus::NOT_SUPPORTED);
        }
        // NVIDIA's GP107 driver reapplies the enabled profiles on each reset and after
        // start. The session has no persistent RM policy object.
        if matches!(
            feature,
            pmu_ls_start::FEATURE_FIRST | pmu_ls_start::FEATURE_SECOND
        ) {
            Ok(0)
        } else {
            Err(NvStatus::NOT_SUPPORTED)
        }
    }

    fn record_feature(&mut self, feature: u32, engine: u32, enabled: bool) -> Result<(), NvStatus> {
        if engine == pmu_ls_start::PMU_ENGINE
            && matches!(
                feature,
                pmu_ls_start::FEATURE_FIRST | pmu_ls_start::FEATURE_SECOND
            )
            && enabled
        {
            Ok(())
        } else {
            Err(NvStatus::NOT_SUPPORTED)
        }
    }

    fn vbios_slot_238(&mut self, _argument: u32) -> Result<u32, NvStatus> {
        Err(NvStatus::NOT_SUPPORTED)
    }

    fn gcx_slot_30(&mut self) -> Result<NvStatus, NvStatus> {
        Err(NvStatus::NOT_SUPPORTED)
    }

    fn page_size(&mut self, memory: pmu_ls_start::Memory) -> Result<NvStatus, NvStatus> {
        Ok(if memory == pmu_ls_start::Memory::Surface {
            NvStatus::OK
        } else {
            NvStatus::NOT_SUPPORTED
        })
    }

    fn address_space_map(
        &mut self,
        memory: pmu_ls_start::Memory,
    ) -> Result<Result<u64, NvStatus>, NvStatus> {
        if memory != pmu_ls_start::Memory::Surface {
            return Err(NvStatus::NOT_SUPPORTED);
        }
        write_image(
            self.aperture,
            self.framebuffer.instance + PAGE,
            self.tables
                .get(PAGE as usize..(2 * PAGE) as usize)
                .ok_or(INVALID_STATE)?,
        )
        .map_err(|_| IO_ERROR)?;
        Ok(Ok(gp107_pmu_init::SURFACE_VA))
    }

    fn instance_block_init(&mut self) -> Result<NvStatus, NvStatus> {
        write_image(
            self.aperture,
            self.framebuffer.instance,
            self.tables.get(..PAGE as usize).ok_or(INVALID_STATE)?,
        )
        .map_err(|_| IO_ERROR)?;
        Ok(NvStatus::OK)
    }

    fn bus_flush(&mut self) -> Result<(), NvStatus> {
        self.flush_instance()
    }

    fn surface_store_address(&mut self, address: u64) -> Result<bool, NvStatus> {
        if address != self.framebuffer.surface {
            return Err(NvStatus::INVALID_ARGUMENT);
        }
        write_image(
            self.aperture,
            self.framebuffer.instance + 2 * PAGE,
            self.tables
                .get((2 * PAGE) as usize..)
                .filter(|bytes| !bytes.is_empty())
                .ok_or(INVALID_STATE)?,
        )
        .map_err(|_| IO_ERROR)?;
        // The Falcon was bound before these directories and PTEs were
        // installed. Flush the CPU writes and invalidate this GP100 PDB
        // before the PMU can fetch or DMA through the new mapping.
        self.flush_instance()?;
        super::invalidate_context_table(
            self.aperture.guard,
            self.framebuffer.instance + PAGE,
            false,
        )
        .map_err(|error| {
            if error == -110 {
                pmu_ls_start::TIMEOUT
            } else {
                IO_ERROR
            }
        })?;
        write_image(
            self.aperture,
            address + pmu_ls_start::SURFACE_ADDRESS_OFFSET,
            &address.to_le_bytes(),
        )
        .map_err(|_| IO_ERROR)?;
        self.flush_instance()?;
        Ok(true)
    }

    fn clock_frequency_khz(&mut self) -> Result<Result<u32, NvStatus>, NvStatus> {
        pmu_level::clock_domain_13_khz(self, false, false)
    }

    fn fuse_slot_150(&mut self) -> Result<(NvStatus, bool), NvStatus> {
        pmu_level::fuse_slot_150(self, false, false, true)
    }

    fn state_dump(&mut self) -> Result<(), NvStatus> {
        self.note(0x4c47_00da, 1);
        Ok(())
    }
}

impl pmu_fbq::Io for PmuIo<'_, '_> {
    type Timeout = u64;

    fn read32(&mut self, offset: u32) -> Result<u32, NvStatus> {
        self.register(offset)
    }

    fn write32(&mut self, offset: u32, value: u32) -> Result<(), NvStatus> {
        self.write_register(offset, value)
    }

    fn surface_read(&mut self, offset: u32, out: &mut [u8]) -> Result<(), NvStatus> {
        if offset % 4 != 0
            || out.len() % 4 != 0
            || u64::from(offset) + out.len() as u64 > u64::from(gp107_pmu_init::SURFACE_BYTES)
        {
            return Err(NvStatus::INVALID_ARGUMENT);
        }
        super::read_snapshot(
            self.aperture,
            self.framebuffer.surface + u64::from(offset),
            out,
        )
        .map_err(|_| IO_ERROR)
    }

    fn surface_write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), NvStatus> {
        if offset % 4 != 0
            || bytes.len() % 4 != 0
            || u64::from(offset) + bytes.len() as u64 > u64::from(gp107_pmu_init::SURFACE_BYTES)
        {
            return Err(NvStatus::INVALID_ARGUMENT);
        }
        write_image(
            self.aperture,
            self.framebuffer.surface + u64::from(offset),
            bytes,
        )
        .map_err(|_| IO_ERROR)
    }

    fn surface_write_command(
        &mut self,
        offset: u32,
        header: &[u8; pmu_fbq::REQUEST_OFFSET as usize],
        request: &[u8],
    ) -> Result<(), NvStatus> {
        let length = header.len() + request.len();
        if length > pmu_fbq::COMMAND_ELEMENT as usize
            || request.len() % 4 != 0
            || u64::from(offset) + u64::from(pmu_fbq::COMMAND_ELEMENT)
                > u64::from(gp107_pmu_init::SURFACE_BYTES)
        {
            return Err(NvStatus::INVALID_ARGUMENT);
        }
        self.surface_write(offset, header)?;
        self.surface_write(offset + header.len() as u32, request)?;
        for remaining in (length as u32..pmu_fbq::COMMAND_ELEMENT).step_by(4) {
            let address = self.framebuffer.surface + u64::from(offset + remaining);
            self.aperture.write(address, 0).map_err(|_| IO_ERROR)?;
        }
        Ok(())
    }

    fn bus_flush(&mut self) -> Result<(), NvStatus> {
        self.flush_instance()
    }

    fn timeout_start(&mut self) -> Result<Self::Timeout, NvStatus> {
        self.now()
    }

    fn timeout_check(&mut self, started: &mut u64, line: u32) -> Result<NvStatus, NvStatus> {
        let status = self.timeout(*started)?;
        if line == pmu_fbq::REPLY_CHECK_LINE && status == NvStatus::OK {
            unsafe { nv_rs_os_schedule_tick() };
        }
        Ok(status)
    }

    fn interrupt_pass(&mut self) -> Result<bool, NvStatus> {
        // Poll the real Falcon interrupt under the exclusive register lease.
        // pmu_irq_service tests the local destination and mask before consuming it.
        Ok(self.register(pmu_irq_service::IRQSTAT)?
            & (pmu_irq_service::BIT_MESSAGE
                | pmu_irq_service::BIT_HALT
                | pmu_irq_service::BIT_EXTERNAL_ERROR)
            != 0)
    }

    fn init_done(&mut self) -> Result<(), NvStatus> {
        let magic = self
            .aperture
            .read(self.framebuffer.surface + BUILD_MAGIC_OFFSET)
            .map_err(|_| IO_ERROR)?;
        self.note(0x4c47_00db, magic);
        Ok(())
    }

    fn gpu_section(&mut self, _begin: bool) -> Result<(), NvStatus> {
        Ok(())
    }

    fn falcon_lookup(&mut self, _falcon: u32) -> Result<Option<bool>, NvStatus> {
        Err(NvStatus::NOT_SUPPORTED)
    }

    fn event_time(&mut self) -> Result<u32, NvStatus> {
        Ok(self.clock.monotonic_ns() as u32)
    }

    fn event(
        &mut self,
        _handler: Option<&'static pmu_events::Handler>,
        message: &[u8; pmu_fbq::MESSAGE_ELEMENT as usize],
    ) -> Result<NvStatus, NvStatus> {
        // The transport handles the detach completion. The probe owns no
        // other PMU clients and records their events without acting on them.
        self.note(
            0x4c47_0184,
            u32::from(message[5]) << 8 | u32::from(message[6]),
        );
        Ok(NvStatus::OK)
    }

    fn state_dump(&mut self, _kind: u32) -> Result<(), NvStatus> {
        Err(IO_ERROR)
    }

    fn halted(&mut self) -> Result<(), NvStatus> {
        Err(INVALID_STATE)
    }
}
