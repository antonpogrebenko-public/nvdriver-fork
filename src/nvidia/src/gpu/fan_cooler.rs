//! Fan PWM cooler and tachometer telemetry helpers (`OBJFAN`).
//!
//! Register layout and formulas from Nouveau (`nvkm/subdev/therm/gm107.c`, `gt215.c`,
//! `fanpwm.c`, and `nvkm/subdev/bios/gpio.c`). Host PWM writes are intentionally
//! disabled so Pascal boards never fight PMU fan control or write unverified PTHERM
//! registers.

use crate::gpu::registers::RegisterIo;
use crate::le;
use nv_rs_abi::NvStatus;

/// GM107+ PGC6 SCI PWM period/config register (bits 12:0 = period; 1000 and 1080 seen on GP102).
pub const GM107_PWM_DIV_REG: u32 = 0x0010_eb10;
/// GM107+ PGC6 SCI PWM programmed duty register (bits 12:0 = duty).
pub const GM107_PWM_DUTY_REG: u32 = 0x0010_eb14;
/// GM107+ PGC6 SCI PWM status period register (bits 12:0 = actual period).
pub const GM107_PWM_STATUS_DIV_REG: u32 = 0x0010_eb20;
/// GM107+ PGC6 SCI PWM status duty register (bits 12:0 = actual duty).
pub const GM107_PWM_STATUS_DUTY_REG: u32 = 0x0010_eb24;
pub const GM107_PWM_MASK: u32 = 0x1fff;

/// GT215-GM107 PMGR tachometer control (bit 0 = enabled) and edge-count registers.
pub const GT215_TACH_CTRL_REG: u32 = 0x0000_e720;
pub const GT215_TACH_COUNT_REG: u32 = 0x0000_e728;

const DCB_GPIO_FUNC_FAN: u8 = 0x09;

/// Decodes GM107/GP102 SCI PWM registers to Linux hwmon `pwm1` (`0..=255`).
///
/// Requires a period the PMU fan gate also accepts (`gp10x_fan::is_sane_pwm_period`, which
/// covers the 1000 and 1080 periods seen on GP102) and rejects bus-error words.
pub fn decode_gm107_pwm_255(div_reg: u32, duty_reg: u32, inverted: bool) -> Option<u8> {
    if (div_reg >> 20) == 0xbad
        || (duty_reg >> 20) == 0xbad
        || div_reg == u32::MAX
        || duty_reg == u32::MAX
    {
        return None;
    }
    let period = div_reg & GM107_PWM_MASK;
    let raw_duty = duty_reg & GM107_PWM_MASK;
    if !crate::gpu::gp10x_fan::is_sane_pwm_period(period) || raw_duty > period {
        return None;
    }
    let eff_duty = if inverted {
        period - raw_duty
    } else {
        raw_duty
    };
    Some(((eff_duty * 255 + period / 2) / period).min(255) as u8)
}

/// Reads the SCI PWM period and duty and decodes them to `pwm1`. `read` returns `None` for
/// an access the bus refused (frozen or removed BAR0); nothing is decoded then, because a
/// duty that reads as 0 after a refused access is not a duty of 0.
pub fn read_gm107_pwm_255(mut read: impl FnMut(u32) -> Option<u32>, inverted: bool) -> Option<u8> {
    let div = read(GM107_PWM_DIV_REG)?;
    let duty = read(GM107_PWM_DUTY_REG)?;
    decode_gm107_pwm_255(div, duty, inverted)
}

/// Decodes GT215-GM107 tachometer RPM (`tach * 60 / 2` when `ctrl` bit 0 is set).
pub fn decode_gt215_tach_rpm(ctrl_reg: u32, count_reg: u32) -> Option<u32> {
    if (ctrl_reg >> 20) == 0xbad
        || (count_reg >> 20) == 0xbad
        || ctrl_reg == u32::MAX
        || count_reg == u32::MAX
        || (ctrl_reg & 1) == 0
    {
        return None;
    }
    Some((count_reg & 0xffff) * 30)
}

/// Reads DCB GPIO v4.1 table from BAR0 PROM (`0x300000`) to check whether the
/// fan PWM output (`DCB_GPIO_FAN = 0x09`) is active-low (`log[0] & 1 != 0`).
///
/// This walks the same DCB to GPIO table chain as `gp10x_fan::dcb_gpio_entries` and is kept
/// apart from it on purpose: it runs at runtime activation with only BAR0 word reads (no ROM image in
/// memory), accepts GPIO entries longer than 5 bytes and returns `None` where the fan-table
/// builder refuses with `FanRefusal::DcbGpio`. Sharing one walker would change which boards
/// each path accepts.
///
/// `rd32` is the activation `try_rd` shape: `None` when BAR0 refuses the word. A refusal or a
/// priv-error word (`hbm_clock::is_bus_error`: `0xbad` in bits 31:20, or all-ones) returns
/// `None`. A word that really reads as zero still decodes, and a zero polarity byte is
/// active-high.
pub fn dcb_fan_pwm_inverted_from_prom(mut rd32: impl FnMut(u64) -> Option<u32>) -> Option<bool> {
    const PROM_BASE: u64 = 0x30_0000;
    let mut rd_u8 = |off: u32| -> Option<u8> {
        let w = rd32(PROM_BASE + u64::from(off & !3))?;
        if crate::gpu::hbm_clock::is_bus_error(w) {
            return None;
        }
        Some(((w >> ((off & 3) * 8)) & 0xff) as u8)
    };
    let dcb_off = u32::from(le::u16(&[rd_u8(0x36)?, rd_u8(0x37)?], 0));
    if dcb_off == 0 || dcb_off > 0x1_0000 {
        return None;
    }
    let sig = [
        rd_u8(dcb_off + 6)?,
        rd_u8(dcb_off + 7)?,
        rd_u8(dcb_off + 8)?,
        rd_u8(dcb_off + 9)?,
    ];
    if !le::idx::eq(&sig, &[0xcb, 0xbd, 0xdc, 0x4e]) {
        return None;
    }
    let gpio_off = u32::from(le::u16(
        &[rd_u8(dcb_off + 0x0a)?, rd_u8(dcb_off + 0x0b)?],
        0,
    ));
    if gpio_off == 0 || gpio_off > 0x1_0000 {
        return None;
    }
    let ver = rd_u8(gpio_off)?;
    let hlen = u32::from(rd_u8(gpio_off + 1)?);
    let cnt = u32::from(rd_u8(gpio_off + 2)?);
    let elen = u32::from(rd_u8(gpio_off + 3)?);
    if ver != 0x41 || hlen < 4 || elen < 5 || cnt == 0 || cnt > 64 {
        return None;
    }
    for i in 0..cnt {
        let e = gpio_off + hlen + i * elen;
        let func = rd_u8(e + 1)?;
        if func == DCB_GPIO_FUNC_FAN {
            let info1 = rd_u8(e + 4)?;
            let log0 = (info1 & 0x30) >> 4;
            return Some((log0 & 1) != 0);
        }
    }
    None
}

/// Fan operating policy mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FanMode {
    AutoCurve,
    ManualPercent(u8),
}

/// Fan cooler & acoustic curve state (`RmFan2XOverride`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FanCoolerState {
    pub mode: FanMode,
    pub zero_rpm_stop_temp_c: u8,
    pub zero_rpm_start_temp_c: u8,
    pub max_temp_c: u8,
    pub min_duty_pct: u8,
    pub max_duty_pct: u8,
    pub current_duty_pct: u8,
    pub fan_running: bool,
}

impl Default for FanCoolerState {
    fn default() -> Self {
        Self::new()
    }
}

impl FanCoolerState {
    pub const fn new() -> Self {
        Self {
            mode: FanMode::AutoCurve,
            zero_rpm_stop_temp_c: 45,
            zero_rpm_start_temp_c: 55,
            max_temp_c: 83,
            min_duty_pct: 30,
            max_duty_pct: 100,
            current_duty_pct: 0,
            fan_running: false,
        }
    }

    /// Evaluates the acoustic/thermal fan curve with zero-RPM hysteresis for `temp_c`
    /// and returns the target duty cycle percentage (`0..=100`).
    pub fn evaluate_curve(&mut self, temp_c: u8) -> u8 {
        if let FanMode::ManualPercent(pct) = self.mode {
            let clamped = pct.min(100);
            self.current_duty_pct = clamped;
            self.fan_running = clamped > 0;
            return clamped;
        }
        if !self.fan_running {
            if temp_c < self.zero_rpm_start_temp_c {
                self.current_duty_pct = 0;
                return 0;
            }
            self.fan_running = true;
        } else if temp_c <= self.zero_rpm_stop_temp_c {
            self.fan_running = false;
            self.current_duty_pct = 0;
            return 0;
        }

        let max_duty = self.max_duty_pct.min(100);
        let min_duty = self.min_duty_pct.min(max_duty);
        if temp_c >= self.max_temp_c {
            self.current_duty_pct = max_duty;
            return max_duty;
        }
        let span_t = u32::from(self.max_temp_c.saturating_sub(self.zero_rpm_start_temp_c)).max(1);
        let delta_t = u32::from(temp_c.saturating_sub(self.zero_rpm_start_temp_c));
        let span_d = u32::from(max_duty.saturating_sub(min_duty));
        let duty =
            (u32::from(min_duty) + (delta_t * span_d) / span_t).min(u32::from(max_duty)) as u8;
        self.current_duty_pct = duty;
        duty
    }

    /// Guarded off: host PTHERM PWM writes are unverified on Pascal and must never
    /// race PMU unit 0x12 fan control.
    pub fn apply_pwm_duty(
        &mut self,
        _io: &mut impl RegisterIo,
        _duty_pct: u8,
    ) -> Result<(), NvStatus> {
        Err(NvStatus::NOT_SUPPORTED)
    }

    /// Reads current fan tachometer RPM via GT215/GM107 `0xe720`/`0xe728`.
    pub fn read_tach_rpm(&self, io: &mut impl RegisterIo) -> Result<u32, NvStatus> {
        let ctrl = io.read32(GT215_TACH_CTRL_REG)?;
        let count = io.read32(GT215_TACH_COUNT_REG)?;
        decode_gt215_tach_rpm(ctrl, count).ok_or(NvStatus::NOT_SUPPORTED)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct MockFanRegs {
        tach_ctrl: u32,
        tach_count: u32,
        writes: u32,
    }

    impl RegisterIo for MockFanRegs {
        fn read32(&mut self, offset: u32) -> Result<u32, NvStatus> {
            match offset {
                GT215_TACH_CTRL_REG => Ok(self.tach_ctrl),
                GT215_TACH_COUNT_REG => Ok(self.tach_count),
                _ => Ok(0),
            }
        }
        fn write32(&mut self, _offset: u32, _value: u32) -> Result<(), NvStatus> {
            self.writes += 1;
            Ok(())
        }
    }

    #[test]
    fn fan_zero_rpm_hysteresis_and_guarded_pwm_work() {
        let mut regs = MockFanRegs {
            tach_ctrl: 1,
            tach_count: 67, // 67 * 30 = 2010 RPM
            writes: 0,
        };
        let mut fan = FanCoolerState::new();
        assert_eq!(fan.evaluate_curve(50), 0);
        assert!(fan.evaluate_curve(60) >= 30);
        assert!(fan.evaluate_curve(50) >= 30);
        assert_eq!(fan.evaluate_curve(45), 0);

        fan.mode = FanMode::ManualPercent(75);
        assert_eq!(fan.evaluate_curve(40), 75);
        assert_eq!(
            fan.apply_pwm_duty(&mut regs, 75),
            Err(NvStatus::NOT_SUPPORTED)
        );
        assert_eq!(regs.writes, 0);
        assert_eq!(fan.read_tach_rpm(&mut regs).unwrap(), 2010);

        regs.tach_ctrl = 0;
        assert_eq!(fan.read_tach_rpm(&mut regs), Err(NvStatus::NOT_SUPPORTED));
    }

    #[test]
    fn decode_gm107_pwm_and_gt215_tach() {
        // Observed GP102 active-low values: period 0x3e8, POST 0x3a7 (6.5%), load 0x328 (19.2%).
        assert_eq!(
            decode_gm107_pwm_255(0x1900_03e8, 0x0000_03a7, true),
            Some(17)
        );
        assert_eq!(
            decode_gm107_pwm_255(0x1900_03e8, 0x0000_0328, true),
            Some(49)
        );
        assert_eq!(
            decode_gm107_pwm_255(0x1900_03e8, 0x0000_03c6, true),
            Some(9)
        );
        assert_eq!(
            decode_gm107_pwm_255(0x1900_03e8, 0x0000_01f4, false),
            Some(128)
        );
        // A 25 kHz board (period 1080) decodes like the 27 kHz one.
        assert_eq!(
            decode_gm107_pwm_255(0x1900_0438, 0x0000_021c, false),
            Some(128)
        );
        assert_eq!(
            decode_gm107_pwm_255(0x1900_0438, 0x0000_021c, true),
            Some(128)
        );
        // Periods outside the fan gate's 540..=2700 window are not decoded.
        assert_eq!(decode_gm107_pwm_255(0x1900_021b, 0x0000_0100, true), None);
        assert_eq!(decode_gm107_pwm_255(0x1900_0a8d, 0x0000_0100, true), None);
        assert_eq!(decode_gm107_pwm_255(0x1900_0000, 0x0000_0000, true), None);
        // A bus error or a duty above the period is rejected.
        assert_eq!(decode_gm107_pwm_255(0xbadf_0000, 0x0000_03a7, true), None);
        assert_eq!(decode_gm107_pwm_255(0x1900_03e8, 0x0000_03e9, true), None);

        // A refused duty read publishes nothing; a duty that really reads 0 is decoded.
        let regs = |duty: Option<u32>| {
            move |reg: u32| match reg {
                GM107_PWM_DIV_REG => Some(0x1900_03e8),
                GM107_PWM_DUTY_REG => duty,
                _ => None,
            }
        };
        assert_eq!(read_gm107_pwm_255(regs(None), false), None);
        assert_eq!(read_gm107_pwm_255(regs(None), true), None);
        assert_eq!(read_gm107_pwm_255(|_| None, true), None);
        assert_eq!(read_gm107_pwm_255(regs(Some(0)), false), Some(0));
        assert_eq!(read_gm107_pwm_255(regs(Some(0)), true), Some(255));
        assert_eq!(read_gm107_pwm_255(regs(Some(0x3a7)), true), Some(17));

        assert_eq!(decode_gt215_tach_rpm(0, 100), None);
        assert_eq!(decode_gt215_tach_rpm(1, 50), Some(1500));
        assert_eq!(decode_gt215_tach_rpm(0xbadf_0001, 50), None);
    }

    /// Traced fan PWM entry `[0x10, 0x09, 0x00, 0x80, info1]` (`gp10x_fan` `OUR_GPIO_ENTRIES`).
    /// Header length is 4 so `info1` is the only byte of PROM word `0xc8`.
    fn fan_gpio_prom(info1: u8) -> [u8; 0xcc] {
        let mut rom = [0u8; 0xcc];
        rom[0x36] = 0x80;
        rom[0x86] = 0xcb;
        rom[0x87] = 0xbd;
        rom[0x88] = 0xdc;
        rom[0x89] = 0x4e;
        rom[0x8a] = 0xc0;
        rom[0xc0] = 0x41;
        rom[0xc1] = 4;
        rom[0xc2] = 1;
        rom[0xc3] = 5;
        rom[0xc4] = 0x10;
        rom[0xc5] = 0x09;
        rom[0xc6] = 0x00;
        rom[0xc7] = 0x80;
        rom[0xc8] = info1;
        rom
    }

    fn read_prom(
        rom: &[u8],
        refuse_at: Option<u32>,
        poison_at: Option<u32>,
    ) -> impl FnMut(u64) -> Option<u32> + '_ {
        move |addr| {
            let off = u32::try_from(addr.wrapping_sub(0x30_0000)).ok()?;
            let aligned = off & !3;
            if refuse_at == Some(aligned) {
                return None;
            }
            if poison_at == Some(aligned) {
                return Some(0xbadf_0000);
            }
            let at = aligned as usize;
            if at.saturating_add(4) > rom.len() {
                return None;
            }
            Some(le::u32(&rom[at..at + 4], 0))
        }
    }

    #[test]
    fn refused_prom_read_leaves_fan_polarity_unknown() {
        let rom = fan_gpio_prom(0xbf);
        // Word `0xc8` is only the polarity byte. Refusing it must not decode as active-high.
        assert_eq!(
            dcb_fan_pwm_inverted_from_prom(read_prom(&rom, Some(0xc8), None)),
            None
        );
    }

    #[test]
    fn bad_prom_word_leaves_fan_polarity_unknown() {
        let rom = fan_gpio_prom(0xbf);
        assert_eq!(
            dcb_fan_pwm_inverted_from_prom(read_prom(&rom, None, Some(0xc8))),
            None
        );
    }

    #[test]
    fn zero_polarity_byte_is_active_high() {
        let rom = fan_gpio_prom(0x00);
        assert_eq!(
            dcb_fan_pwm_inverted_from_prom(read_prom(&rom, None, None)),
            Some(false)
        );
    }

    #[test]
    fn inverted_polarity_decodes_period_1000_duty_935_as_pwm_17() {
        // Traced active-low info1 `0xbf` (`log[0]` bit 0 set), same entry as `OUR_GPIO_ENTRIES`.
        let rom = fan_gpio_prom(0xbf);
        let inverted = dcb_fan_pwm_inverted_from_prom(read_prom(&rom, None, None)).unwrap();
        // Observed GP102 values: period 1000 (`0x3e8`), duty 935 (`0x3a7`) -> pwm 17.
        assert_eq!(
            decode_gm107_pwm_255(0x1900_03e8, 0x0000_03a7, inverted),
            Some(17)
        );
    }
}
