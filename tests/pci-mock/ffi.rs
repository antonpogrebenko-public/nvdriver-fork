#[path = "../../src/nvidia/kernel/fifo_ids.rs"]
#[allow(dead_code)]
mod fifo_ids;
#[path = "../../src/nvidia/kernel/pci.rs"]
#[allow(dead_code)]
mod pci;
#[path = "../../src/nvidia/kernel/timer.rs"]
#[allow(dead_code)]
mod timer;
use core::{ffi::c_void, num::NonZeroU32};
use nv_rs_abi::NvStatus;
use nv_rs_core::fifo::{context, lpwr, preempt};
use nv_rs_core::{
    fifo::deadline::{self, Mode, Program},
    gpu::{
        gv100::load::access::PciAddress,
        pmu_init, pmu_irq, pmu_sequence, timeout,
        timer::{self as ptimer, interrupt::Kind},
        RuntimeVariant,
    },
};

mod gpu {
    use super::{c_void, pci::LinuxPci};

    pub struct GpuLease(pub LinuxPci);
    pub struct LockedGpuRegisters;

    impl GpuLease {
        pub fn pci_token(&self) -> *mut c_void {
            self.0.token()
        }
        pub fn matches_pci(&self, pci: *mut c_void) -> bool {
            self.pci_token() == pci
        }
        pub fn same_owner(&self, other: &Self) -> bool {
            self.matches_pci(other.pci_token())
        }
        pub fn identity(&self) -> Result<(u32, u32), i32> {
            Ok((0x14, 0))
        }
        pub unsafe fn lock_register_io(&self) -> Result<LockedGpuRegisters, i32> {
            Ok(LockedGpuRegisters)
        }
    }

    impl nv_rs_core::gpu::registers::RegisterIo for LockedGpuRegisters {
        fn read32(&mut self, _: u32) -> Result<u32, super::NvStatus> {
            panic!("fixture only admits IRQ MMIO")
        }
        fn write32(&mut self, _: u32, _: u32) -> Result<(), super::NvStatus> {
            panic!("fixture only admits IRQ MMIO")
        }
    }
}

mod clock {
    pub struct LinuxClock;
    impl LinuxClock {
        pub fn system_time(&self) -> nv_rs_core::gpu::timer::init::SystemTime {
            panic!("fixture only admits the FIFO clock")
        }
    }
}

unsafe extern "C" {
    fn nv_rs_fixture_owner() -> *mut c_void;
    fn nv_rs_fixture_command_read_error(error: i32);
    fn nv_rs_fixture_bus_master_enabled() -> bool;
    fn nv_rs_fixture_bus_master_clears() -> u32;
    fn nv_rs_pci_revoke_bus_master_for_suspend(pci: *mut c_void);
    fn nv_rs_pci_clear_suspend_dma_revoked(pci: *mut c_void) -> bool;
    fn nv_rs_pci_set_bar0_frozen(pci: *mut c_void, frozen: bool);
    fn nv_rs_fixture_queries() -> u32;
    fn nv_rs_fixture_balanced() -> bool;
    fn nv_rs_fixture_clean() -> bool;
    fn nv_rs_fixture_no_access() -> bool;
    fn nv_rs_fixture_disconnect_target();
    fn nv_rs_fixture_config(offset: u32, value: u32, error: i32);
    fn nv_rs_fixture_config_reads() -> u32;
    fn nv_rs_fixture_set_pending(value: u32);
    fn nv_rs_fixture_pending() -> u32;
    fn nv_rs_fixture_set_timer(lo: u32, hi: u32);
    fn nv_rs_fixture_alarm() -> u32;
    fn nv_rs_fixture_countdown() -> u32;
    fn nv_rs_fixture_reads() -> u32;
    fn nv_rs_fixture_writes() -> u32;
    fn nv_rs_fixture_lock_state(pci: *mut c_void) -> u32;
    fn nv_rs_fixture_context_word(offset: u32) -> u32;
    fn nv_rs_fixture_pmu_mutex_setup();
    fn nv_rs_fixture_pmu_mutex_owner() -> u32;
    fn nv_rs_fixture_pmu_return_id() -> u32;
    fn nv_rs_fixture_pmu_init_setup(pci: *mut c_void);
    fn nv_rs_fixture_pmu_reply_setup(pci: *mut c_void, sequence: u32);
    fn nv_rs_fixture_pmu_consume_commands();
    fn nv_rs_fixture_pmu_init_finish() -> u32;
    fn nv_rs_fixture_pmu_irq_set() -> u32;
    fn nv_rs_fixture_pmu_irq_clear() -> u32;
}
#[test]
fn actual_pci_and_fifo_owners_preserve_reference_and_irq_boundaries() {
    let mut owner = unsafe { pci::LinuxPci::from_probe(nv_rs_fixture_owner()).unwrap() };
    let mut boot_bus_master = pci::BootBusMaster::default();
    unsafe {
        let generation = pci::nv_rs_pci_suspend_dma_gen(owner.token());
        nv_rs_fixture_command_read_error(-5);
        assert_eq!(boot_bus_master.enable(owner.token()), Err(-5));
        assert!(nv_rs_fixture_bus_master_enabled());
        assert_eq!(boot_bus_master.confirm_disabled_for_gen(owner.token(), generation), Err(-5));
        assert!(!nv_rs_fixture_bus_master_enabled());
        assert!(boot_bus_master.may_be_enabled());
        nv_rs_fixture_command_read_error(0);
        assert_eq!(boot_bus_master.confirm_disabled_for_gen(owner.token(), generation), Ok(()));
        assert!(!boot_bus_master.may_be_enabled());

        boot_bus_master.enable(owner.token()).unwrap();
        nv_rs_pci_revoke_bus_master_for_suspend(owner.token());
        assert!(nv_rs_pci_clear_suspend_dma_revoked(owner.token()));
        owner.bus_master(true).unwrap();
        let clears = nv_rs_fixture_bus_master_clears();
        assert_eq!(boot_bus_master.confirm_disabled_for_gen(owner.token(), generation), Err(pci::ESTALE));
        assert_eq!(nv_rs_fixture_bus_master_clears(), clears);
        assert!(nv_rs_fixture_bus_master_enabled());
        owner.bus_master(false).unwrap();
    }

    let address = PciAddress {
        domain: i32::MAX as u32,
        bus: 255,
        slot: 31,
        function: 7,
    };
    assert_eq!(owner.pci_function_present(address), Ok(true));
    assert!(unsafe { nv_rs_fixture_balanced() && nv_rs_fixture_no_access() });
    assert_eq!(
        owner.pci_function_present(PciAddress {
            function: 6,
            ..address
        }),
        Ok(false)
    );
    let queries = unsafe { nv_rs_fixture_queries() };
    for invalid in [
        PciAddress {
            domain: 0x80000000,
            ..address
        },
        PciAddress {
            slot: 32,
            ..address
        },
        PciAddress {
            function: 8,
            ..address
        },
    ] {
        assert_eq!(owner.pci_function_present(invalid), Err(-22));
    }
    assert_eq!(unsafe { nv_rs_fixture_queries() }, queries);
    unsafe { nv_rs_fixture_config(0xffc, u32::MAX, 0) };
    assert_eq!(
        owner.read_function_config32(address, 0xffc),
        Ok(Some(u32::MAX))
    );
    assert_eq!(
        owner.read_function_config32(
            PciAddress {
                function: 6,
                ..address
            },
            0xffc
        ),
        Ok(None)
    );
    unsafe { nv_rs_fixture_config(0xffc, 0, 0x86) };
    assert_eq!(owner.read_function_config32(address, 0xffc), Err(-5));
    let reads = unsafe { nv_rs_fixture_config_reads() };
    assert_eq!(owner.read_function_config32(address, 1), Err(-22));
    assert_eq!(owner.read_function_config32(address, 0x1000), Err(-34));
    assert_eq!(unsafe { nv_rs_fixture_config_reads() }, reads);
    assert!(unsafe { nv_rs_fixture_balanced() && nv_rs_fixture_no_access() });
    unsafe { nv_rs_fixture_disconnect_target() };
    assert_eq!(owner.pci_function_present(address), Ok(false));
    assert_eq!(owner.read_function_config32(address, 0), Err(-19));
    assert!(unsafe { nv_rs_fixture_balanced() && nv_rs_fixture_no_access() });
    let queries = unsafe { nv_rs_fixture_queries() };
    unsafe { owner.mark_removed() };
    assert_eq!(owner.pci_function_present(address), Err(-19));
    assert_eq!(owner.read_function_config32(address, 0), Err(-19));
    assert_eq!(unsafe { nv_rs_fixture_queries() }, queries);
    drop(owner);
    assert!(unsafe {
        nv_rs_fixture_clean() && nv_rs_fixture_balanced() && nv_rs_fixture_no_access()
    });
    validate_fifo_deadlines();
    validate_pmu_init();
}

fn validate_pmu_init() {
    let owner = unsafe { pci::LinuxPci::from_probe(nv_rs_fixture_owner()).unwrap() };
    unsafe { nv_rs_fixture_pmu_init_setup(owner.token()) };
    let mut mailbox = pci::PmuMailbox::default();
    let mut hooks = BootstrapHooks;
    let mut scratch = [0; pmu_init::MAX_FRAME];
    let mut reply_scratch = [0; 64];
    let mut runtime = |_: pci::PmuRuntimeMessage<'_>| panic!("unexpected bootstrap callback");
    use nv_rs_core::gpu::gv100::stall_routes::{Engine, StallRoutes};
    let registered = [Engine::new(0xe).unwrap()];
    let mut post_init = PostInitFixture { stage: 0 };
    let mut poll = pci::PmuPoll {
        mailbox: &mut mailbox,
        handlers: &mut hooks,
        post_init: &mut post_init,
        power_route: nv_rs_core::gpu::pmu_post_init::PowerReady::Host,
        dmem_bytes: 0x4000,
        scratch: &mut scratch,
        reply_scratch: &mut reply_scratch,
        runtime: &mut runtime,
    };
    let mut source_owner = PollOwner::default();
    let writes = unsafe { nv_rs_fixture_writes() };
    let unsupported = unsafe {
        owner.poll_pmu_irqs(
            &StallRoutes::new(&[]),
            &registered,
            &mut source_owner,
            &mut poll,
        )
    };
    assert_eq!(unsupported, Err(NvStatus::NOT_SUPPORTED));
    assert_eq!(unsafe { nv_rs_fixture_writes() }, writes);
    assert!(!source_owner.entered);
    source_owner.may_sleep = true;
    let routes = StallRoutes::new(&[]);
    {
        use nv_rs_core::gpu::pmu_wait::{Services, WAIT_SOURCES};
        let mut startup = unsafe {
            pci::PmuStartup::new(&owner, &routes, &registered, &mut source_owner, &mut poll)
        };
        assert!(!startup.lifecycle().unwrap().unwrap().falcon_initialized);
        assert_eq!(startup.service_interrupts(&WAIT_SOURCES), Ok(()));
        assert!(startup.lifecycle().unwrap().unwrap().falcon_initialized);
        assert_eq!(unsafe { nv_rs_fixture_pmu_irq_set() }, 0x40);
        assert_eq!(unsafe { nv_rs_fixture_pmu_irq_clear() }, 0x40);
    }
    assert_eq!(unsafe { nv_rs_fixture_pmu_init_finish() }, 0x302c);
    assert_eq!(post_init.stage, 6);
    assert!(mailbox.lifecycle(false).falcon_initialized);
    assert_eq!(
        mailbox.boot_phase(),
        nv_rs_core::gpu::pmu_post_init::Phase::Complete
    );
    assert_eq!(source_owner.passes, 1);
    assert!(!source_owner.entered);
    let request = || pmu_sequence::Request {
        queue: 1,
        payload: &[2, 0x10, 0x33, 0x44, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12],
        output_bytes: 16,
    };
    let submitted = unsafe { owner.submit_pmu_command(&mut mailbox, request()) }.unwrap();
    assert_eq!(
        submitted,
        pmu_sequence::Submitted {
            ticket: pmu_sequence::Ticket {
                sequence: 1,
                cookie: 0
            },
            offset: 0x400,
        }
    );
    assert_eq!(unsafe { owner.read_in_irq(0x10a804) }, Ok(0x2c));
    assert_eq!(unsafe { owner.read_in_irq(0x10a1c4) }, Ok(0x400));
    unsafe {
        nv_rs_pci_set_bar0_frozen(owner.token(), true);
        let frozen_reads = nv_rs_fixture_reads();
        let frozen_writes = nv_rs_fixture_writes();
        assert_eq!(owner.read_in_irq(0x10a804), Err(-19));
        assert_eq!(owner.write_in_irq(0x10a804, 0), Err(-19));
        assert_eq!(nv_rs_fixture_reads(), frozen_reads);
        assert_eq!(nv_rs_fixture_writes(), frozen_writes);
        nv_rs_pci_set_bar0_frozen(owner.token(), false);
        assert_eq!(owner.read_in_irq(0x10a804), Ok(0x2c));
    }
    unsafe { nv_rs_fixture_pmu_reply_setup(owner.token(), u32::from(submitted.ticket.sequence)) };

    let mut calls = 0;
    let mut runtime = |message: pci::PmuRuntimeMessage<'_>| {
        match (calls, message) {
            (
                0,
                pci::PmuRuntimeMessage::Reply {
                    command,
                    status,
                    notify,
                    payload,
                },
            ) => {
                assert_eq!(command, submitted);
                assert_eq!(status, NvStatus(0x40));
                assert!(notify);
                assert_eq!(
                    payload,
                    [
                        2, 0x10, 0x33, 0x44, 0, 0x35, 0, 0, 0x78, 0x56, 0x34, 0x12, 0xef, 0xbe,
                        0xad, 0xde
                    ]
                );
            }
            (1, pci::PmuRuntimeMessage::Event(payload)) => assert_eq!(payload, [3, 4, 0, 0]),
            _ => panic!("unexpected runtime message"),
        }
        calls += 1;
        Ok(())
    };
    let mut poll = pci::PmuPoll {
        mailbox: &mut mailbox,
        handlers: &mut hooks,
        post_init: &mut post_init,
        power_route: nv_rs_core::gpu::pmu_post_init::PowerReady::Host,
        dmem_bytes: 0x4000,
        scratch: &mut scratch,
        reply_scratch: &mut reply_scratch,
        runtime: &mut runtime,
    };
    assert_eq!(
        unsafe { owner.poll_pmu_irqs(&routes, &registered, &mut source_owner, &mut poll) },
        Ok(())
    );
    assert_eq!(calls, 2);
    assert_eq!(unsafe { nv_rs_fixture_pmu_init_finish() }, 0x6c);
    unsafe { nv_rs_fixture_pmu_reply_setup(owner.token(), 2) };
    let mut callbacks = 0;
    let mut runtime = |message: pci::PmuRuntimeMessage<'_>| {
        if let pci::PmuRuntimeMessage::Reply { command, .. } = message {
            assert_eq!(command.ticket.sequence, 2);
            callbacks += 1;
        }
        Ok(())
    };
    let mut poll = pci::PmuPoll {
        mailbox: &mut mailbox,
        handlers: &mut hooks,
        post_init: &mut post_init,
        power_route: nv_rs_core::gpu::pmu_post_init::PowerReady::Host,
        dmem_bytes: 0x4000,
        scratch: &mut scratch,
        reply_scratch: &mut reply_scratch,
        runtime: &mut runtime,
    };
    let data = timeout::Data {
        gpu: None,
        default_us: 100,
        default_flags: timeout::OS_TIMER | timeout::BYPASS_THREAD_STATE | timeout::BYPASS_CPU_YIELD,
    };
    let mut clock = CommandClock(0, 1);
    let mut deadline = timeout::Token::start(&mut clock, &data, 0, 0).unwrap();
    let mut startup =
        unsafe { pci::PmuStartup::new(&owner, &routes, &registered, &mut source_owner, &mut poll) };
    let reused = startup
        .submit_sync(&mut clock, &data, &mut deadline, request())
        .unwrap();
    assert_eq!(reused.offset, submitted.offset);
    assert_eq!(reused.ticket.sequence, 2);
    clock.1 = 200_000;
    let mut deadline = timeout::Token::start(&mut clock, &data, 0, 0).unwrap();
    let Err(pmu_sequence::Error::InFlight(late, status)) =
        startup.submit_sync(&mut clock, &data, &mut deadline, request())
    else {
        panic!("expected a timed-out published command")
    };
    assert_eq!((late.ticket.sequence, status), (3, timeout::EXPIRED));
    assert_eq!(late.offset, submitted.offset);
    unsafe { nv_rs_fixture_pmu_reply_setup(owner.token(), 3) };
    use nv_rs_core::gpu::pmu_wait::{Services, WAIT_SOURCES};
    assert_eq!(startup.service_interrupts(&WAIT_SOURCES), Ok(()));
    assert_eq!(callbacks, 1);
    assert_eq!(unsafe { nv_rs_fixture_pmu_init_finish() }, 0x6c);
    unsafe { nv_rs_fixture_pmu_consume_commands() };
    let after_late = unsafe { owner.submit_pmu_command(&mut mailbox, request()) }.unwrap();
    assert_eq!(
        (after_late.ticket.sequence, after_late.offset),
        (4, late.offset)
    );
    drop(owner);
    assert!(unsafe { nv_rs_fixture_clean() });
}

#[derive(Default)]
struct PollOwner {
    may_sleep: bool,
    entered: bool,
    passes: usize,
}

impl nv_rs_core::gpu::stall_scope::Owner for PollOwner {
    type Context = usize;

    fn thermal_poll(&mut self) -> Result<(), NvStatus> {
        assert!(!self.entered);
        Ok(())
    }

    fn connected(&mut self) -> Result<bool, NvStatus> {
        Ok(true)
    }

    fn enter_interrupt_context(&mut self) -> Result<Self::Context, NvStatus> {
        assert!(!self.entered);
        self.entered = true;
        Ok(1)
    }

    fn augment(
        &mut self,
        _: &mut nv_rs_core::gpu::gv100::stall_routes::Engines,
    ) -> Result<(), NvStatus> {
        assert!(self.entered);
        Ok(())
    }

    fn dispatch_other(
        &mut self,
        _: nv_rs_core::gpu::gv100::stall_routes::Engine,
    ) -> Result<nv_rs_core::gpu::bringup::ExecutedStatus, NvStatus> {
        panic!("fixture reports only the PMU interrupt")
    }

    fn finish_thermal(&mut self) -> Result<(), NvStatus> {
        panic!("fixture reports only the PMU interrupt")
    }

    fn expire_source_diagnostics(&mut self) -> Result<(), NvStatus> {
        assert!(self.entered);
        Ok(())
    }

    fn leave_interrupt_context(&mut self, context: usize) -> Result<(), NvStatus> {
        assert!(self.entered);
        assert_eq!(context, 1);
        self.entered = false;
        Ok(())
    }
}

impl pci::PmuPollOwner for PollOwner {
    fn pmu_message_policy(
        &mut self,
    ) -> Result<Option<nv_rs_core::gpu::pmu_deferred::Policy>, NvStatus> {
        assert!(self.entered);
        Ok(Some(nv_rs_core::gpu::pmu_deferred::Policy {
            defer_enabled: true,
            may_sleep: self.may_sleep,
            gpu_power_state: 0,
            defer_suppressed: false,
        }))
    }

    fn record_pmu_residual(&mut self, pending: u32) -> Result<(), NvStatus> {
        assert!(self.entered);
        assert_eq!(pending, 0x40);
        self.passes += 1;
        Ok(())
    }
}

impl pci::PmuStartupOwner for PollOwner {
    fn command_provider_faulted(&mut self) -> Result<bool, NvStatus> {
        Ok(false)
    }

    fn emulation_wait_allowed(&mut self) -> Result<bool, NvStatus> {
        Ok(false)
    }

    fn report_poll_expiry(&mut self, _: Option<u64>) {
        assert!(!self.entered);
    }

    fn report_wait_expiry(&mut self, _: u64) {
        panic!("fixture reaches readiness");
    }
}

struct CommandClock(u64, u64);

impl timeout::Io for CommandClock {
    fn monotonic_ns(&mut self) -> Result<u64, NvStatus> {
        self.0 += self.1;
        Ok(self.0)
    }
    fn tick_resolution_ns(&mut self) -> Result<u64, NvStatus> {
        Ok(1)
    }
    fn gpu_state(&mut self, _: timeout::GpuId) -> Result<timeout::GpuState, NvStatus> {
        unreachable!()
    }
    fn timer_candidates(
        &mut self,
        _: timeout::GpuId,
    ) -> Result<timeout::TimerCandidates, NvStatus> {
        unreachable!()
    }
    fn gpu_time_ns(&mut self, _: timeout::GpuId) -> Result<u64, NvStatus> {
        unreachable!()
    }
    fn gpu_delay_ns(&mut self, _: timeout::GpuId, _: u64) -> Result<(), NvStatus> {
        unreachable!()
    }
    fn os_delay_us(&mut self, _: u32) -> Result<(), NvStatus> {
        unreachable!()
    }
    fn yield_cpu(&mut self, _: Option<timeout::GpuId>, _: bool) -> Result<(), NvStatus> {
        unreachable!()
    }
    fn thread_timeout(&mut self, _: Option<timeout::GpuId>) -> Result<NvStatus, NvStatus> {
        unreachable!()
    }
    fn journal_timeout(&mut self, _: Option<timeout::GpuId>, line: u32) -> Result<(), NvStatus> {
        assert_eq!(line, nv_rs_core::gpu::pmu_wait::REPLY_WAIT_LINE);
        Ok(())
    }
    fn log_gpu_deadline(&mut self, _: u64, _: u64) -> Result<(), NvStatus> {
        unreachable!()
    }
}

struct PostInitFixture {
    stage: usize,
}

impl PostInitFixture {
    fn step(&mut self, expected: usize) {
        assert_eq!(self.stage, expected);
        self.stage += 1;
    }
}

impl nv_rs_core::gpu::pmu_post_init::Services for PostInitFixture {
    fn refresh_metadata(&mut self) -> Result<(), NvStatus> {
        self.step(0);
        Ok(())
    }

    fn uses_firmware_timer_config(&mut self) -> Result<bool, NvStatus> {
        Ok(false)
    }

    fn publish_timer_config(&mut self, config: [u8; 20]) -> Result<(), NvStatus> {
        self.step(1);
        assert_eq!(config, [0; 20]);
        Ok(())
    }

    fn report_invalid_timer_config(&mut self) {
        panic!("fixture uses local timer data");
    }

    fn install_queues(
        &mut self,
        init: &mut pmu_init::Init,
    ) -> Result<nv_rs_core::gpu::bringup::ExecutedStatus, NvStatus> {
        self.step(2);
        assert_eq!(init.queues[2].bytes, 64);
        Ok(nv_rs_core::gpu::bringup::ExecutedStatus::completed(
            NvStatus::OK,
        ))
    }

    fn update_falcon_value(&mut self, value: u16) -> Result<(), NvStatus> {
        self.step(3);
        assert_eq!(value, 0);
        Ok(())
    }

    fn delegate_client_notification(&mut self) -> Result<bool, NvStatus> {
        panic!("fixture uses the host route");
    }

    fn notify_clients(&mut self) -> Result<nv_rs_core::gpu::bringup::ExecutedStatus, NvStatus> {
        self.step(4);
        Ok(nv_rs_core::gpu::bringup::ExecutedStatus::completed(
            NvStatus::OK,
        ))
    }

    fn publish_power_ready(
        &mut self,
        _: nv_rs_core::gpu::pmu_post_init::PowerReady,
    ) -> Result<(), NvStatus> {
        self.step(5);
        Ok(())
    }
}

struct BootstrapHooks;

impl pmu_irq::Handlers for BootstrapHooks {
    fn service_bit_5(&mut self) -> Result<(), NvStatus> {
        panic!("bit 5 is masked in the fixture");
    }
    fn service_bit_4(&mut self) -> Result<(), NvStatus> {
        panic!("bit 4 is masked in the fixture");
    }
    fn report_mailbox_marker(&mut self) {
        panic!("fixture does not send the mailbox marker");
    }
}

struct FixtureTimer {
    pci: *mut c_void,
    now: u64,
    last: Option<Program>,
}

impl deadline::Timer for FixtureTimer {
    fn sample(&mut self) -> Result<u64, NvStatus> {
        assert_eq!(unsafe { nv_rs_fixture_lock_state(self.pci) }, 2);
        Ok(self.now)
    }
    fn program(&mut self, program: Program) -> Result<(), NvStatus> {
        assert_eq!(unsafe { nv_rs_fixture_lock_state(self.pci) }, 2);
        self.last = Some(program);
        Ok(())
    }
}

// Called from the existing fixture test because the C fixture is a singleton.
fn validate_fifo_deadlines() {
    let pci = unsafe { pci::LinuxPci::from_probe(nv_rs_fixture_owner()).unwrap() };
    validate_fifo_context(&pci);
    let gpu = gpu::GpuLease(pci.try_lease().unwrap());
    let mut fifo = unsafe { fifo_ids::FifoNamespace::attach_gv100(gpu, 2).ok().unwrap() };
    let mut timer = FixtureTimer {
        pci: pci.token(),
        now: 500,
        last: None,
    };
    let mode = Mode {
        fifo_countdown: false,
        timer_alternate: false,
    };
    let mut first = fifo.reserve_native_pair().ok().unwrap();
    let mut later = fifo.reserve_native_pair().ok().unwrap();
    assert_eq!(
        first.schedule_deadline(256, 0),
        Err(fifo_ids::Error::Unpublished)
    );
    assert_eq!(fifo.close(), Err(fifo_ids::Error::Busy));
    first.mark_gpu_visible().unwrap();
    later.mark_gpu_visible().unwrap();
    first.schedule_deadline(256, 0).unwrap();
    later.schedule_deadline(1024, 0).unwrap();
    unsafe { nv_rs_fixture_set_pending(0) };
    assert_eq!(
        unsafe {
            fifo.service_deadline_irq(&pci, Kind::Alarm, &mut timer, mode, |_| {
                panic!("a nonpending interrupt cannot dispatch")
            })
        },
        Ok(None)
    );
    assert_eq!(timer.last, None);
    unsafe { nv_rs_fixture_set_pending(3) };
    let mut expired = None;
    let first_group = first.group().unwrap();
    let result = unsafe {
        fifo.service_deadline_irq(&pci, Kind::Alarm, &mut timer, mode, |group| {
            assert_eq!(nv_rs_fixture_lock_state(pci.token()), 0);
            assert_eq!(nv_rs_fixture_pending(), 1);
            assert_eq!(
                first.release_after_gpu_quiescence(),
                Err(fifo_ids::Error::Busy)
            );
            expired = Some(group);
            Ok(())
        })
    };
    assert_eq!(result, Ok(Some(Ok(()))));
    assert_eq!(expired, Some(first_group));
    assert_eq!(timer.last, Some(Program::Alarm(10_500)));
    validate_bar0_timer(&pci, &fifo, mode);
    unsafe {
        first.release_after_gpu_quiescence().unwrap();
        later.release_after_gpu_quiescence().unwrap();
    }
    let mut reused = fifo.reserve_native_pair().ok().unwrap();
    assert_eq!(reused.group(), Ok(0));
    assert_eq!(reused.cancel_deadline(), Ok(false));
    timer.last = None;
    unsafe { fifo.rearm_deadlines(&mut timer, mode).unwrap() };
    assert_eq!(timer.last, None);
    reused.rollback_unpublished().unwrap();
    fifo.close().unwrap();
    drop(pci);
    assert!(unsafe { nv_rs_fixture_clean() });
}

fn validate_fifo_context(pci: &pci::LinuxPci) {
    let descriptor = context::Descriptor {
        address: 0x123_456_000,
        address_space_70: 1,
        coherency_7c: 1,
    };
    let policy = preempt::Policy {
        blocked_917: 0,
        lost_or_disabled_918: 0,
        blocked_926: 0,
        restriction_enabled_52f3: true,
        restriction_disabled_52f2: false,
    };
    let mut rejected = context::Command::new(&descriptor, 4, 16, 0x1234_5678)
        .ok()
        .unwrap();
    let writes = unsafe { nv_rs_fixture_writes() };
    let result = unsafe {
        pci.submit_fifo_context(&mut rejected, &policy, |_| {
            assert_eq!(nv_rs_fixture_lock_state(pci.token()), 4);
            Ok(true)
        })
    };
    assert_eq!(result.unwrap().status(), NvStatus(0x40));
    assert_eq!(unsafe { nv_rs_fixture_writes() }, writes);
    assert_eq!(unsafe { nv_rs_fixture_lock_state(pci.token()) }, 0);
    let mut command = context::Command::new(&descriptor, 4, 16, 0x1234_5678)
        .ok()
        .unwrap();
    let result = unsafe {
        pci.submit_fifo_context(&mut command, &policy, |runlist| {
            assert_eq!(runlist, 4);
            assert_eq!(nv_rs_fixture_lock_state(pci.token()), 4);
            Ok(false)
        })
    };
    assert_eq!(result.unwrap().status(), NvStatus::OK);
    assert_eq!(unsafe { nv_rs_fixture_writes() } - writes, 2);
    assert_eq!(unsafe { nv_rs_fixture_context_word(0x2270) }, 0x3012_3456);
    assert_eq!(unsafe { nv_rs_fixture_context_word(0x2274) }, 0x0040_5678);
    assert_eq!(unsafe { nv_rs_fixture_lock_state(pci.token()) }, 0);

    let writes = unsafe { nv_rs_fixture_writes() };
    unsafe { nv_rs_fixture_pmu_mutex_setup() };
    let mut owner = ContextOwner {
        pci,
        mutex: lpwr::mutex::Mutex::default(),
        lookups: 0,
    };
    let mut wrapper = context::Dispatch::default();
    let mut power_reference = lpwr::Reference::default();
    let outer = unsafe {
        pci.dispatch_fifo_context(
            &mut wrapper,
            context::DispatchInput {
                descriptor: Some(&descriptor),
                runlist: 4,
                control: 7,
                thread_flags_48: 0,
            },
            &mut power_reference.context_owner(&mut owner),
        )
    };
    assert_eq!(outer.unwrap().status(), NvStatus::OK);
    assert_eq!(wrapper.child_status().unwrap().status(), NvStatus(0x40));
    assert_eq!(wrapper.command_phase(), Some(context::Phase::Restricted));
    assert_eq!(unsafe { nv_rs_fixture_writes() } - writes, 3);
    assert_eq!(unsafe { nv_rs_fixture_context_word(0x2274) }, 0x0040_5678);
    assert_eq!(unsafe { nv_rs_fixture_pmu_mutex_owner() }, 0);
    assert_eq!(unsafe { nv_rs_fixture_pmu_return_id() }, 0xbacd0042);
    assert_eq!(owner.mutex.phase(), lpwr::mutex::Phase::Idle);
    assert!(!wrapper.power_reference_held());
    assert_eq!(owner.lookups, 2);
}

struct ContextOwner<'a> {
    pci: &'a pci::LinuxPci,
    mutex: lpwr::mutex::Mutex,
    lookups: u8,
}

impl context::DispatchPolicy for ContextOwner<'_> {
    fn restriction_policy(&mut self) -> preempt::Policy {
        preempt::Policy {
            blocked_917: 0,
            lost_or_disabled_918: 0,
            blocked_926: 0,
            restriction_enabled_52f3: true,
            restriction_disabled_52f2: false,
        }
    }
    fn restricted(&mut self, runlist: u8) -> Result<bool, NvStatus> {
        assert_eq!(runlist, 4);
        let lock = unsafe { nv_rs_fixture_lock_state(self.pci.token()) };
        assert_eq!(lock, if self.lookups == 0 { 0 } else { 4 });
        self.lookups += 1;
        Ok(matches!(
            self.mutex.phase(),
            lpwr::mutex::Phase::Held { .. }
        ))
    }
    fn runlist_count(&mut self) -> Result<u32, NvStatus> {
        Ok(16)
    }
    fn diagnostic(&mut self, _: context::DispatchDiagnostic) {
        panic!("fixture admits outer dispatch");
    }
}

impl lpwr::Services for ContextOwner<'_> {
    fn pmu_policy(&mut self) -> Result<Option<lpwr::Policy>, NvStatus> {
        Ok(Some(lpwr::Policy {
            enabled_271: true,
            engine_mask_e0: 4,
            engine0_policy_130: 0,
        }))
    }
    fn try_acquire(&mut self, slot: u32, token: u32) -> Result<lpwr::Attempt, NvStatus> {
        assert_eq!((slot, token), (6, 0));
        assert_eq!(unsafe { nv_rs_fixture_lock_state(self.pci.token()) }, 0);
        unsafe { self.pci.try_pmu_lpwr_mutex(&mut self.mutex, token) }
    }
    fn release(&mut self, slot: u32, token: u32) -> Result<(), NvStatus> {
        assert_eq!((slot, token), (6, 0x42));
        assert_eq!(unsafe { nv_rs_fixture_lock_state(self.pci.token()) }, 0);
        unsafe { self.pci.release_pmu_lpwr_mutex(&mut self.mutex, token) }
    }
    fn engine_enabled(&mut self, _: u8) -> Result<bool, NvStatus> {
        panic!("fixture acquires a mutex token")
    }
    fn disable_engine(&mut self, _: u8) -> Result<(), NvStatus> {
        panic!("fixture acquires a mutex token")
    }
}

fn validate_bar0_timer(pci: &pci::LinuxPci, fifo: &fifo_ids::FifoNamespace, mode: Mode) {
    let mut state = timer::DeadlineState::from_timer(ptimer::State {
        runtime: RuntimeVariant::PfMonolithic,
        usermode_enabled_96c: false,
        retry_times_2510: 2,
        error_count_2514: 0,
    });
    let fields = timer::DeadlineFields {
        parent_present: true,
        connected_915: true,
        blocked_917: 0,
        lost_or_disabled_918: 0,
        blocked_926: 0,
        access_state_908: 0,
    };
    let mut diagnostics = Vec::new();
    {
        let mut diagnostic = |message| {
            assert_eq!(unsafe { nv_rs_fixture_lock_state(pci.token()) }, 2);
            diagnostics.push(message);
        };
        let mut source = unsafe {
            timer::DeadlineTimer::new(
                pci,
                &mut state,
                &fields,
                NonZeroU32::new(8).unwrap(),
                &mut diagnostic,
            )
            .unwrap()
        };
        unsafe { nv_rs_fixture_set_timer(512, 0) };
        let reads = unsafe { nv_rs_fixture_reads() };
        let writes = unsafe { nv_rs_fixture_writes() };
        unsafe { fifo.rearm_deadlines(&mut source, mode).unwrap() };
        assert_eq!(unsafe { nv_rs_fixture_alarm() }, 10_512);
        assert_eq!(unsafe { nv_rs_fixture_reads() } - reads, 6);
        assert_eq!(unsafe { nv_rs_fixture_writes() } - writes, 1);
        let countdown_mode = Mode {
            fifo_countdown: true,
            timer_alternate: true,
        };
        unsafe { nv_rs_fixture_set_pending(2) };
        let reads = unsafe { nv_rs_fixture_reads() };
        let writes = unsafe { nv_rs_fixture_writes() };
        assert_eq!(
            unsafe {
                fifo.service_deadline_irq(pci, Kind::Countdown, &mut source, countdown_mode, |_| {
                    panic!("future entry must stay queued")
                })
            },
            Ok(Some(Ok(())))
        );
        assert_eq!(unsafe { nv_rs_fixture_countdown() }, 10_000);
        // Pending check, expiry sample and a fresh sample for rearm.
        assert_eq!(unsafe { nv_rs_fixture_reads() } - reads, 7);
        assert_eq!(unsafe { nv_rs_fixture_writes() } - writes, 2);
        unsafe { nv_rs_fixture_set_timer(513, 0) };
        let writes = unsafe { nv_rs_fixture_writes() };
        assert_eq!(
            unsafe { fifo.rearm_deadlines(&mut source, mode) },
            Err(NvStatus(0x55))
        );
        let reads = unsafe { nv_rs_fixture_reads() };
        assert_eq!(
            unsafe { fifo.rearm_deadlines(&mut source, mode) },
            Err(NvStatus(0x55))
        );
        assert_eq!(unsafe { nv_rs_fixture_reads() }, reads);
        assert_eq!(unsafe { nv_rs_fixture_writes() }, writes);
    }
    assert!(state.recovery_required());
    assert_eq!(state.time_state().error_count_2514, 1);
    assert_eq!(diagnostics, [timer::DeadlineDiagnostic::UnstableLow(513)]);
}
