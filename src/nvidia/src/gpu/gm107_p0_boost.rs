//! First GM107 graphics PLL operating point, per qualified board (`BOARDS`).
//!
//! EVGA GTX 750 Ti (10de:1380, 3842:3751): the 2,039,000 kHz VBIOS point drives the
//! graphics clock through a divide-by-two path. Its HUBK07 and HUBK06 targets use the
//! ROM's 92% and 90% ratios.
//!
//! Dell Quadro M2000M (10de:13b0, 1028:06d9): the same transition with the board's own
//! entry routes, its 1,137 MHz VPstate row-0 target (GPC N = 40, SDM -8) and the hub
//! coefficients, divider field and voltage duty that stock 580 leaves on this board at that
//! point (read-only register observation, [O]).
//!
//! The caller must own exclusive clock, voltage and register access from
//! boost through restore, including against firmware and other clock owners.
//! The initial routes are checked against the captured board state. The
//! caller supplies the PCI identity from the same device as the backend and
//! retains its ownership until the saved state is restored or invalidated
//! by reset, removal, or loss of exclusive access.

use super::hbm_clock::is_bus_error;
use super::registers::RegisterIo;
use nv_rs_abi::NvStatus;

const BOOT0: u32 = 0x000000;
const PWM_PERIOD: u32 = 0x020340;
const PWM_DUTY: u32 = 0x020344;
const PWM_PENDING: u32 = 1 << 31;
const PERIOD: u32 = 96;
const VOLTAGE_SETTLE_US: u32 = 2_000;

const GPC_PLL: u32 = 0x137000;
const GPC_COEFF: u32 = 0x137004;
const GPC_SDM: u32 = 0x13700c;
const GPC_DETECTOR_SCALE: u32 = 0x137010;
const GPC_DETECTOR_CONTROL: u32 = 0x137014;
const GPC_UPDATE: u32 = 0x13701c;
const GPC_COMPLETION: u32 = 0x1328a0;
const UPDATE_SETUP: u32 = 1 << 22;
const UPDATE_TRIGGER: u32 = 1 << 31;
const UPDATE_DONE: u32 = 1 << 24;
/// The entry coefficients (`0x137004`) seen and qualified (#1183, #1201): latched N 0x12 or
/// 0x14, M = 8, P = 2, nothing else set. GTX 750 Ti: both observed. Quadro M2000M: only 0x21408
/// observed ([O], read-only under nvidia_rs); 0x21208 is admitted for it from the 750 Ti.
const QUALIFIED_ENTRY_COEFF: [u32; 2] = [0x21208, 0x21408];
const DETECTOR_WRITE_ENABLE: u32 = 1 << 7;
const GPC_REF_SOURCE: u32 = 0x137120;
const GPC_REF_DIVIDER: u32 = 0x137140;
const GPC_SOURCE: u32 = 0x137160;
const GPC_DIVIDER: u32 = 0x1371d0;
const GPC_MUX_BIT: u32 = 1;

const MUX: u32 = 0x137100;
const HUBK07_PLL: u32 = 0x137040;
const HUBK07_REF_SOURCE: u32 = 0x137128;
const HUBK07_REF_DIVIDER: u32 = 0x137148;
const HUBK07_SOURCE: u32 = 0x137168;
const HUBK07_DIVIDER: u32 = 0x1371d8;
const HUBK07_MUX_BIT: u32 = 1 << 2;
const HUBK06_PLL: u32 = 0x1370e0;
const HUBK06_REF_SOURCE: u32 = 0x13713c;
const HUBK06_REF_DIVIDER: u32 = 0x13715c;
const HUBK06_SOURCE: u32 = 0x13717c;
const HUBK06_DIVIDER: u32 = 0x13726c;
const HUBK06_SOURCE_PLL: u32 = 1 << 8;
const HUBK06_SOURCE_DIVIDER: u32 = 1 << 30;
const SOURCE_PLL: u32 = 1 << 28;

const PLL_ENABLE: u32 = 1;
const PLL_SYNC: u32 = 1 << 2;
const PLL_DETECTOR: u32 = 1 << 5;
const PLL_LOCKED: u32 = 1 << 17;
const PLL_IDLE: u32 = 1 << 16;
const PLL_ACTIVE: u32 = PLL_ENABLE | PLL_SYNC | PLL_DETECTOR | PLL_LOCKED;
const PLL_LOCK_WAIT_US: u32 = 500;
const GPC_UPDATE_WAIT_US: u32 = 500;
const GPC_ENABLE_DELAY_US: u32 = 40;
const FALLBACK_DIVIDER: u32 = 0x81200202;

/// The per-board constants of the one transition. Everything else (order, polls, checks,
/// restore) is common. Final route values are derived from the entry values: a source gains
/// `SOURCE_PLL` (HUBK07) or `HUBK06_SOURCE_DIVIDER | HUBK06_SOURCE_PLL` (HUBK06), and the
/// HUBK06 divider loses `hubk06_divider_mask`.
// The GTX 750 Ti values under their original names, for the existing transition tests.
#[cfg(test)]
const BOOT_DUTY: u32 = BOARDS[0].boot_duty_min;
#[cfg(test)]
const BOOST_DUTY: u32 = BOARDS[0].boost_duty;
#[cfg(test)]
const GPC_N: u32 = BOARDS[0].gpc_n;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Board {
    device_id: u16,
    /// Subsystem device in bits 31:16, subsystem vendor in bits 15:0.
    subsystem_id: u32,
    /// Admitted entry voltage duties (inclusive). The restore returns to the entry duty read at
    /// admission.
    boot_duty_min: u32,
    boot_duty_max: u32,
    boost_duty: u32,
    /// Target GPC N; also the completion echo.
    gpc_n: u32,
    /// Signed SDM byte: staged in bits 15:8, then committed in both bytes.
    gpc_sdm: u32,
    gpc_pll_entry: u32,
    /// Bits of the GPC PLL control compared at admission. Known difference between restore and
    /// entry: the M2000M enters with bit 4 set after a stock-prepared boot ([O], 0x10010) and a
    /// restore leaves it clear (0x10000); the mask admits both so a restored board can boost
    /// again, and the restore does not claim to return that bit.
    gpc_pll_entry_mask: u32,
    /// The GPC fallback divider (`0x1371d0`) and the hub fallback dividers, unchanged by the
    /// transition.
    gpc_divider: u32,
    hub_divider: u32,
    hubk07_source: u32,
    hubk07_coeff: u32,
    hubk06_coeff: u32,
    /// Admitted HUBK06 (source, divider) entry pairs.
    hubk06_entries: [(u32, u32); 2],
    hubk06_divider_mask: u32,
}

const BOARDS: [Board; 2] = [
    // EVGA GTX 750 Ti (#798, #1201). Boost duty 0x48 = 1.050 V per this board's voltage table.
    Board {
        device_id: 0x1380,
        subsystem_id: 0x3751_3842,
        boot_duty_min: 0x3a,
        boot_duty_max: 0x3a,
        boost_duty: 0x48,
        gpc_n: 36,
        gpc_sdm: 0x08,
        gpc_pll_entry: PLL_IDLE,
        gpc_pll_entry_mask: u32::MAX,
        gpc_divider: FALLBACK_DIVIDER,
        hub_divider: FALLBACK_DIVIDER,
        hubk07_source: 0x2000_0003,
        hubk07_coeff: 0x12c13,
        hubk06_coeff: 0x1220f,
        hubk06_entries: [(0x2000_0003, FALLBACK_DIVIDER), (0x6000_0003, 0x8120_0002)],
        hubk06_divider_mask: 0x3f00,
    },
    // Dell Quadro M2000M. Entry values: read-only reads under nvidia_rs after a stock-prepared
    // boot. Targets: GPC N/SDM, hub coefficients, HUBK06 divider field and duty 0x4c as read
    // back (read-only) from this board under stock 580 at its 1,137 MHz P0 point [O]; N = 40
    // with SDM -8 gives the VBIOS VPstate row-0 clock (1,137 MHz).
    Board {
        device_id: 0x13b0,
        subsystem_id: 0x06d9_1028,
        // Seen at entry after stock-prepared boots: 0x32, 0x34 (idle duty left by stock).
        // Entry duties observed across boots under nvidia_rs after stock prep ([O]): 0x32, 0x34.
        boot_duty_min: 0x32,
        boot_duty_max: 0x34,
        boost_duty: 0x4c,
        gpc_n: 40,
        gpc_sdm: 0xf8,
        gpc_pll_entry: PLL_IDLE,
        gpc_pll_entry_mask: !0x10,
        gpc_divider: 0x8710_0202,
        hub_divider: 0x8710_0202,
        hubk07_source: 0x0000_0003,
        hubk07_coeff: 0x11f0c,
        hubk06_coeff: 0x13013,
        hubk06_entries: [(0x4000_0003, 0x8710_0002), (0x4000_0003, 0x8710_0002)],
        hubk06_divider_mask: 0x3f,
    },
];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ClockError {
    UnsupportedBoard,
    Register { offset: u32, status: NvStatus },
    Readback { offset: u32, value: u32 },
    Timeout { offset: u32 },
}

#[derive(Debug, PartialEq, Eq)]
pub enum BoostError {
    Preflight(ClockError),
    Transition {
        cause: ClockError,
        recovery: Result<(), RestoreError>,
    },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum Stage {
    Voltage,
    Gpc,
    HubK07,
    HubK06,
}

/// Fallback state for one transition on the GPU that produced it.
#[must_use = "retain this state until the graphics clocks are restored"]
#[derive(Debug, PartialEq, Eq)]
pub struct SavedGraphicsClock {
    board: &'static Board,
    /// The voltage duty at admission, restored last.
    entry_duty: u32,
    hubk06_source: u32,
    hubk06_divider: u32,
    /// Entry `0x137004` and `0x137010`: the latched N/P and detector scale the stock down
    /// path returns to.
    entry_coeff: u32,
    entry_scale: u32,
    /// Whether the down slide's coefficient update has been confirmed by its completion echo.
    /// `Unconfirmed` after a timeout: the coefficient register already holds the entry N, so a
    /// retry must see the echo (or re-run the update) before it leaves the PLL.
    slide: Slide,
    stage: Stage,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Slide {
    NotStarted,
    Unconfirmed,
    Confirmed,
}

#[derive(Debug, PartialEq, Eq)]
pub struct RestoreError {
    pub cause: ClockError,
    pub saved: SavedGraphicsClock,
}

fn read(io: &mut impl RegisterIo, offset: u32) -> Result<u32, ClockError> {
    let value = io
        .read32(offset)
        .map_err(|status| ClockError::Register { offset, status })?;
    if is_bus_error(value) {
        return Err(ClockError::Readback { offset, value });
    }
    Ok(value)
}

fn write(io: &mut impl RegisterIo, offset: u32, value: u32) -> Result<(), ClockError> {
    io.write32(offset, value)
        .map_err(|status| ClockError::Register { offset, status })
}

fn check(
    io: &mut impl RegisterIo,
    offset: u32,
    mask: u32,
    expected: u32,
) -> Result<(), ClockError> {
    let value = read(io, offset)?;
    if value & mask != expected {
        return Err(ClockError::Readback { offset, value });
    }
    Ok(())
}

fn poll(
    io: &mut impl RegisterIo,
    offset: u32,
    mask: u32,
    expected: u32,
    wait_us: u32,
    delay_us: &mut impl FnMut(u32),
) -> Result<(), ClockError> {
    for _ in 0..wait_us {
        if read(io, offset)? & mask == expected {
            return Ok(());
        }
        delay_us(1);
    }
    check(io, offset, mask, expected).map_err(|error| match error {
        ClockError::Readback { value, .. } if !is_bus_error(value) => {
            ClockError::Timeout { offset }
        }
        other => other,
    })
}

fn change(io: &mut impl RegisterIo, offset: u32, mask: u32, bits: u32) -> Result<(), ClockError> {
    let old = read(io, offset)?;
    let new = (old & !mask) | bits;
    if old != new {
        write(io, offset, new)?;
    }
    Ok(())
}

fn set_voltage(
    io: &mut impl RegisterIo,
    duty: u32,
    delay_us: &mut impl FnMut(u32),
) -> Result<(), ClockError> {
    check(io, PWM_PERIOD, u32::MAX, PERIOD)?;
    poll(io, PWM_DUTY, PWM_PENDING, 0, VOLTAGE_SETTLE_US, delay_us)?;
    if read(io, PWM_DUTY)? != duty {
        write(io, PWM_PERIOD, PERIOD)?;
        write(io, PWM_DUTY, PWM_PENDING | duty)?;
        poll(io, PWM_DUTY, u32::MAX, duty, VOLTAGE_SETTLE_US, delay_us)?;
        delay_us(VOLTAGE_SETTLE_US);
    }
    check(io, PWM_PERIOD, u32::MAX, PERIOD)
}

fn capture(
    io: &mut impl RegisterIo,
    device_id: u16,
    subsystem_id: u32,
) -> Result<SavedGraphicsClock, ClockError> {
    let board: &'static Board = BOARDS
        .iter()
        .find(|b| b.device_id == device_id && b.subsystem_id == subsystem_id)
        .ok_or(ClockError::UnsupportedBoard)?;
    check(io, BOOT0, 0xfff0_0000, 0x1170_0000)?;
    // Admission (our policy; stock's transition accepts any latched N and P). Both paths run
    // the latched N at P = 1 with the GPC on the PLL at the raised voltage, and restore writes
    // the latched P back while the PLL is still selected; the other bits are carried into those
    // writes. Only the whole coefficients seen and qualified on this board are admitted. This
    // also refuses re-entry (N = the target), whose stale completion echo the update poll
    // could accept.
    let latched = read(io, GPC_COEFF)?;
    if !QUALIFIED_ENTRY_COEFF.contains(&latched) {
        return Err(ClockError::Readback {
            offset: GPC_COEFF,
            value: latched,
        });
    }
    let entry_duty = read(io, PWM_DUTY)?;
    if !(board.boot_duty_min..=board.boot_duty_max).contains(&entry_duty) {
        return Err(ClockError::Readback {
            offset: PWM_DUTY,
            value: entry_duty,
        });
    }
    for (offset, mask, value) in [
        (PWM_PERIOD, u32::MAX, PERIOD),
        (MUX, GPC_MUX_BIT | HUBK07_MUX_BIT, 0),
        (GPC_PLL, board.gpc_pll_entry_mask, board.gpc_pll_entry),
        // The stock transition (`_nv020801rm`) accepts any latched N and P, detector
        // scale, detector limits and SDM low byte: it rewrites or carries them. M is
        // carried into the final coefficient, so it must already be 8.
        (GPC_COEFF, 0xff, 0x08),
        (GPC_SDM, 0xffff_0000, 0x0200_0000),
        (GPC_DETECTOR_CONTROL, u32::MAX, 0xe600_1e00),
        (GPC_UPDATE, 0xffff_0000, 0x4100_0000),
        (GPC_REF_SOURCE, u32::MAX, 3),
        (GPC_REF_DIVIDER, u32::MAX, 0x8710_0606),
        (GPC_SOURCE, u32::MAX, 3),
        (GPC_DIVIDER, u32::MAX, board.gpc_divider),
        (HUBK07_PLL, u32::MAX, PLL_IDLE),
        (HUBK07_REF_SOURCE, u32::MAX, 3),
        (HUBK07_REF_DIVIDER, u32::MAX, board.hub_divider),
        (HUBK07_SOURCE, u32::MAX, board.hubk07_source),
        (HUBK07_DIVIDER, u32::MAX, board.hub_divider),
        (HUBK06_PLL, u32::MAX, PLL_IDLE),
        (HUBK06_REF_SOURCE, u32::MAX, 3),
        (HUBK06_REF_DIVIDER, u32::MAX, board.hub_divider),
    ] {
        check(io, offset, mask, value)?;
    }
    let hubk06_source = read(io, HUBK06_SOURCE)?;
    let hubk06_divider = match board
        .hubk06_entries
        .iter()
        .find(|(source, _)| *source == hubk06_source)
    {
        Some((_, divider)) => *divider,
        None => {
            return Err(ClockError::Readback {
                offset: HUBK06_SOURCE,
                value: hubk06_source,
            });
        }
    };
    check(io, HUBK06_DIVIDER, u32::MAX, hubk06_divider)?;
    // The restore target is the admitted coefficient: refuse if a later read disagrees.
    let entry_coeff = read(io, GPC_COEFF)?;
    if entry_coeff != latched {
        return Err(ClockError::Readback {
            offset: GPC_COEFF,
            value: entry_coeff,
        });
    }
    let entry_scale = read(io, GPC_DETECTOR_SCALE)?;
    Ok(SavedGraphicsClock {
        board,
        entry_duty,
        hubk06_source,
        hubk06_divider,
        entry_coeff,
        entry_scale,
        slide: Slide::NotStarted,
        stage: Stage::Voltage,
    })
}

fn set_detector_scale(io: &mut impl RegisterIo, scale: u32) -> Result<(), ClockError> {
    let control = read(io, GPC_DETECTOR_CONTROL)?;
    write(io, GPC_DETECTOR_CONTROL, control | DETECTOR_WRITE_ENABLE)?;
    let prior = read(io, GPC_DETECTOR_SCALE)?;
    write(io, GPC_DETECTOR_SCALE, (prior & !0x7f) | scale)?;
    write(io, GPC_DETECTOR_CONTROL, control)
}

fn enable_gpc(
    io: &mut impl RegisterIo,
    board: &Board,
    delay_us: &mut impl FnMut(u32),
) -> Result<(), ClockError> {
    // The adaptive PLL starts from the latched N at P=2 (`_nv020801rm` writes P=2
    // whatever the latched P). The post-mux divider write changes P to 1 before the
    // N/SDM update.
    write(io, GPC_REF_DIVIDER, 0x8710_0606)?;
    write(io, GPC_REF_SOURCE, 3)?;
    let retained = read(io, GPC_COEFF)?;
    write(io, GPC_COEFF, (retained & !(0x3f << 16)) | (2 << 16))?;
    let limits = read(io, GPC_UPDATE)?;
    write(io, GPC_UPDATE, limits)?;

    // The first scale keeps the latched low seven bits under a fixed 0xe00.
    let scale = read(io, GPC_DETECTOR_SCALE)?;
    let detector = read(io, GPC_DETECTOR_CONTROL)?;
    write(io, GPC_DETECTOR_CONTROL, detector | DETECTOR_WRITE_ENABLE)?;
    write(io, GPC_DETECTOR_SCALE, 0xe00 | (scale & 0x7f))?;
    write(io, GPC_DETECTOR_CONTROL, detector)?;
    set_detector_scale(io, 25)?;
    write(io, GPC_DETECTOR_CONTROL, detector)?;

    write(io, GPC_PLL, PLL_IDLE | PLL_ENABLE)?;
    delay_us(GPC_ENABLE_DELAY_US);
    let control = PLL_IDLE | PLL_ENABLE | PLL_DETECTOR;
    write(io, GPC_PLL, control)?;
    write(io, GPC_PLL, control | PLL_SYNC)?;
    poll(
        io,
        GPC_PLL,
        PLL_ACTIVE,
        PLL_ACTIVE,
        PLL_LOCK_WAIT_US,
        delay_us,
    )?;
    change(io, MUX, GPC_MUX_BIT, GPC_MUX_BIT)?;
    check(io, MUX, GPC_MUX_BIT, GPC_MUX_BIT)?;
    change(io, GPC_SOURCE, SOURCE_PLL, SOURCE_PLL)?;
    write(io, GPC_COEFF, (retained & !(0x3f << 16)) | (1 << 16))?;
    set_detector_scale(io, 25)?;

    // Signed SDM +2048 is staged in the high byte and committed in the low
    // byte. The completion bit is independent of PLL lock.
    let sdm = read(io, GPC_SDM)?;
    write(io, GPC_UPDATE, limits | UPDATE_SETUP)?;
    write(io, GPC_SDM, (sdm & !0xff00) | (board.gpc_sdm << 8))?;
    change(io, GPC_COEFF, 0xff00, board.gpc_n << 8)?;
    write(io, GPC_UPDATE, limits | UPDATE_SETUP | UPDATE_TRIGGER)?;
    check(
        io,
        GPC_UPDATE,
        UPDATE_SETUP | UPDATE_TRIGGER,
        UPDATE_SETUP | UPDATE_TRIGGER,
    )?;
    delay_us(1);
    // The low byte echoes the applied N in the two stock captures. A
    // completion for the retained N must not be accepted for this update.
    poll(
        io,
        GPC_COMPLETION,
        UPDATE_DONE | 0xff,
        UPDATE_DONE | board.gpc_n,
        GPC_UPDATE_WAIT_US,
        delay_us,
    )?;
    write(
        io,
        GPC_SDM,
        (sdm & !0xffff) | (board.gpc_sdm << 8) | board.gpc_sdm,
    )?;
    write(io, GPC_UPDATE, limits | UPDATE_SETUP)?;
    write(io, GPC_UPDATE, limits)
}

fn enable_hub_pll(
    io: &mut impl RegisterIo,
    control: u32,
    ref_source: u32,
    ref_divider: u32,
    divider_value: u32,
    coeff: u32,
    delay_us: &mut impl FnMut(u32),
) -> Result<(), ClockError> {
    write(io, ref_divider, divider_value)?;
    write(io, ref_source, 3)?;
    write(io, control + 4, coeff)?;
    write(io, control, PLL_IDLE | PLL_ENABLE)?;
    poll(
        io,
        control,
        PLL_LOCKED,
        PLL_LOCKED,
        PLL_LOCK_WAIT_US,
        delay_us,
    )?;
    write(io, control, PLL_IDLE | PLL_ENABLE | PLL_SYNC)?;
    check(io, control, PLL_ACTIVE, PLL_ENABLE | PLL_SYNC | PLL_LOCKED)
}

fn boost(
    io: &mut impl RegisterIo,
    saved: &mut SavedGraphicsClock,
    delay_us: &mut impl FnMut(u32),
) -> Result<(), ClockError> {
    let b = saved.board;
    set_voltage(io, b.boost_duty, delay_us)?;

    saved.stage = Stage::Gpc;
    enable_gpc(io, b, delay_us)?;

    saved.stage = Stage::HubK07;
    enable_hub_pll(
        io,
        HUBK07_PLL,
        HUBK07_REF_SOURCE,
        HUBK07_REF_DIVIDER,
        b.hub_divider,
        b.hubk07_coeff,
        delay_us,
    )?;
    change(io, MUX, HUBK07_MUX_BIT, HUBK07_MUX_BIT)?;
    check(io, MUX, HUBK07_MUX_BIT, HUBK07_MUX_BIT)?;
    change(io, HUBK07_SOURCE, SOURCE_PLL, SOURCE_PLL)?;

    saved.stage = Stage::HubK06;
    enable_hub_pll(
        io,
        HUBK06_PLL,
        HUBK06_REF_SOURCE,
        HUBK06_REF_DIVIDER,
        b.hub_divider,
        b.hubk06_coeff,
        delay_us,
    )?;
    change(io, HUBK06_DIVIDER, b.hubk06_divider_mask, 0)?;
    change(
        io,
        HUBK06_SOURCE,
        HUBK06_SOURCE_DIVIDER,
        HUBK06_SOURCE_DIVIDER,
    )?;
    change(io, HUBK06_SOURCE, HUBK06_SOURCE_PLL, HUBK06_SOURCE_PLL)?;

    for (offset, mask, value) in [
        (GPC_COEFF, u32::MAX, 0x10008 | (b.gpc_n << 8)),
        (GPC_UPDATE, UPDATE_SETUP | UPDATE_TRIGGER, 0),
        (
            GPC_SDM,
            u32::MAX,
            0x0200_0000 | (b.gpc_sdm << 8) | b.gpc_sdm,
        ),
        (GPC_PLL, PLL_ACTIVE, PLL_ACTIVE),
        (GPC_SOURCE, u32::MAX, 0x1000_0003),
        (HUBK07_PLL, PLL_ACTIVE, PLL_ENABLE | PLL_SYNC | PLL_LOCKED),
        (HUBK07_PLL + 4, u32::MAX, b.hubk07_coeff),
        (HUBK07_SOURCE, u32::MAX, b.hubk07_source | SOURCE_PLL),
        (HUBK06_PLL, PLL_ACTIVE, PLL_ENABLE | PLL_SYNC | PLL_LOCKED),
        (HUBK06_PLL + 4, u32::MAX, b.hubk06_coeff),
        (
            HUBK06_DIVIDER,
            u32::MAX,
            saved.hubk06_divider & !b.hubk06_divider_mask,
        ),
        (
            HUBK06_SOURCE,
            u32::MAX,
            saved.hubk06_source | HUBK06_SOURCE_DIVIDER | HUBK06_SOURCE_PLL,
        ),
        (
            MUX,
            GPC_MUX_BIT | HUBK07_MUX_BIT,
            GPC_MUX_BIT | HUBK07_MUX_BIT,
        ),
        (PWM_DUTY, u32::MAX, b.boost_duty),
    ] {
        check(io, offset, mask, value)?;
    }
    Ok(())
}

fn disable_pll(
    io: &mut impl RegisterIo,
    offset: u32,
    delay_us: &mut impl FnMut(u32),
) -> Result<(), ClockError> {
    let control = read(io, offset)?;
    if control & PLL_ACTIVE != 0 {
        change(io, offset, PLL_SYNC, 0)?;
        change(io, offset, PLL_ENABLE, 0)?;
        change(io, offset, PLL_DETECTOR, 0)?;
    }
    poll(io, offset, PLL_ACTIVE, 0, PLL_LOCK_WAIT_US, delay_us)
}

/// Selects the board's first graphics PLL point from its initial state.
/// Pass the subsystem device in bits 31:16 and subsystem vendor in bits 15:0.
/// The recovery result reports whether the fallback routes, GPC cleanup,
/// and restored PWM setting were confirmed after a transition failure.
/// Failed recovery returns the state needed to retry restore on the same GPU.
pub fn boost_gm107_p0(
    io: &mut impl RegisterIo,
    device_id: u16,
    subsystem_id: u32,
    mut delay_us: impl FnMut(u32),
) -> Result<SavedGraphicsClock, BoostError> {
    let mut saved = capture(io, device_id, subsystem_id).map_err(BoostError::Preflight)?;
    if let Err(cause) = boost(io, &mut saved, &mut delay_us) {
        let recovery = restore_gm107_p0(io, saved, &mut delay_us);
        return Err(BoostError::Transition { cause, recovery });
    }
    Ok(saved)
}

/// Read-only: confirms by read-back that the board presents an entry state
/// `boost_gm107_p0` admits (fallback routes, idle PLLs, boot voltage setting).
/// Writes nothing. This is the admission of `boost_gm107_p0`, for a caller that
/// must know the clocks are not boosted without holding a valid saved state.
pub fn verify_gm107_p0_entry(
    io: &mut impl RegisterIo,
    device_id: u16,
    subsystem_id: u32,
) -> Result<(), ClockError> {
    capture(io, device_id, subsystem_id).map(drop)
}

/// Confirms the pre-boost routes and GPC cleanup before restoring the
/// voltage. An error before these checks pass leaves the last commanded
/// voltage in effect.
/// Restore consumes the saved state on success and returns it on error.
/// Use it only with the GPU and uninterrupted ownership that produced it.
/// The inactive PLL coefficients retain their programmed values.
pub fn restore_gm107_p0(
    io: &mut impl RegisterIo,
    mut saved: SavedGraphicsClock,
    mut delay_us: impl FnMut(u32),
) -> Result<(), RestoreError> {
    restore_routes_and_voltage(io, &mut saved, &mut delay_us)
        .map_err(|cause| RestoreError { cause, saved })
}

/// The stock down path (`offline_fallback_retune`, both QEMU captures): while the GPC PLL is
/// still selected, a completion-checked update slides N back to the entry's latched N, the
/// detector scale goes to `0xe00 | (entry & 0x7f)` (as on the way up; both captures write
/// `0xe19` from an `0xe19` entry) and P goes back to 2. The PLL leaves in its entry state,
/// so the completion echo is the latched N again and the next boost cannot see a stale echo of
/// the target. A missing completion stops here, still on the PLL, as stock does (`0x65`).
fn slide_gpc_to_entry(
    io: &mut impl RegisterIo,
    saved: &mut SavedGraphicsClock,
    delay_us: &mut impl FnMut(u32),
) -> Result<(), ClockError> {
    if saved.slide == Slide::Confirmed {
        return Ok(());
    }
    let selected = read(io, MUX)? & GPC_MUX_BIT != 0;
    let active = read(io, GPC_PLL)? & PLL_ACTIVE == PLL_ACTIVE;
    if !selected || !active {
        // Nothing to slide: the GPC already left the PLL.
        saved.slide = Slide::Confirmed;
        return Ok(());
    }
    let entry_n = (saved.entry_coeff >> 8) & 0xff;
    let coeff = read(io, GPC_COEFF)?;
    let echoed = |value: u32| value & (UPDATE_DONE | 0xff) == UPDATE_DONE | entry_n;
    // A retry after a timeout counts the slide only if the echo now shows the entry N.
    let late = saved.slide == Slide::Unconfirmed && echoed(read(io, GPC_COMPLETION)?);
    let mut result = Ok(());
    if !late && ((coeff >> 8) & 0xff != entry_n || saved.slide == Slide::Unconfirmed) {
        let limits = read(io, GPC_UPDATE)? & !(UPDATE_SETUP | UPDATE_TRIGGER);
        let sdm = read(io, GPC_SDM)?;
        // From the first write on, the slide may be under way even if a write reports an
        // error (it may still have reached the device): a retry must see the echo or repeat
        // the update.
        saved.slide = Slide::Unconfirmed;
        write(io, GPC_UPDATE, limits | UPDATE_SETUP)?;
        write(io, GPC_SDM, sdm & !0xff00)?;
        write(io, GPC_COEFF, (coeff & !0xff00) | (entry_n << 8))?;
        write(io, GPC_UPDATE, limits | UPDATE_SETUP | UPDATE_TRIGGER)?;
        delay_us(1);
        result = poll(
            io,
            GPC_COMPLETION,
            UPDATE_DONE | 0xff,
            UPDATE_DONE | entry_n,
            GPC_UPDATE_WAIT_US,
            delay_us,
        );
        // Stock clears the update and restores the detector even when the completion
        // expires (`native_expired`); only the P = 2 write is skipped.
        write(io, GPC_SDM, sdm & !0xffff)?;
        write(io, GPC_UPDATE, limits | UPDATE_SETUP)?;
        write(io, GPC_UPDATE, limits)?;
    } else if late {
        // An earlier attempt may have stopped after its update and before its SDM cleanup
        // completed. Finish it without a second update; nothing changes if it completed. The
        // route restore clears and checks the update bits.
        change(io, GPC_SDM, 0xffff, 0)?;
    }
    let detector = read(io, GPC_DETECTOR_CONTROL)? & !DETECTOR_WRITE_ENABLE;
    write(io, GPC_DETECTOR_CONTROL, detector | DETECTOR_WRITE_ENABLE)?;
    write(io, GPC_DETECTOR_SCALE, 0xe00 | (saved.entry_scale & 0x7f))?;
    write(io, GPC_DETECTOR_CONTROL, detector)?;
    result?;
    let coeff = read(io, GPC_COEFF)?;
    write(
        io,
        GPC_COEFF,
        (coeff & !(0x3f << 16)) | (saved.entry_coeff & (0x3f << 16)),
    )?;
    // A write can be acknowledged and never reach the device. Read back what the slide wrote and
    // the completion poll does not cover before the retry state is released. A mismatch leaves
    // the slide unconfirmed; a retry repeats the SDM cleanup, the detector and P writes through
    // the late-completion path.
    check(io, GPC_SDM, 0xffff, 0)?;
    check(
        io,
        GPC_DETECTOR_SCALE,
        u32::MAX,
        0xe00 | (saved.entry_scale & 0x7f),
    )?;
    check(io, GPC_COEFF, u32::MAX, saved.entry_coeff)?;
    // Confirmed only once P is back and verified: a retry after a failed read or write here
    // repeats the detector and P writes through the late-completion path.
    saved.slide = Slide::Confirmed;
    Ok(())
}

fn restore_routes_and_voltage(
    io: &mut impl RegisterIo,
    saved: &mut SavedGraphicsClock,
    mut delay_us: impl FnMut(u32),
) -> Result<(), ClockError> {
    if saved.stage >= Stage::HubK06 {
        change(io, HUBK06_SOURCE, HUBK06_SOURCE_PLL, 0)?;
        let mask = saved.board.hubk06_divider_mask;
        change(io, HUBK06_DIVIDER, mask, saved.hubk06_divider & mask)?;
        change(
            io,
            HUBK06_SOURCE,
            HUBK06_SOURCE_DIVIDER,
            saved.hubk06_source & HUBK06_SOURCE_DIVIDER,
        )?;
        check(io, HUBK06_SOURCE, u32::MAX, saved.hubk06_source)?;
        check(io, HUBK06_DIVIDER, u32::MAX, saved.hubk06_divider)?;
        disable_pll(io, HUBK06_PLL, &mut delay_us)?;
    }
    if saved.stage >= Stage::HubK07 {
        change(io, HUBK07_SOURCE, SOURCE_PLL, 0)?;
        change(io, MUX, HUBK07_MUX_BIT, 0)?;
        check(io, MUX, HUBK07_MUX_BIT, 0)?;
        check(io, HUBK07_SOURCE, u32::MAX, saved.board.hubk07_source)?;
        check(io, HUBK07_DIVIDER, u32::MAX, saved.board.hub_divider)?;
        disable_pll(io, HUBK07_PLL, &mut delay_us)?;
    }
    if saved.stage >= Stage::Gpc {
        // Only a completed GPC transition (later stages reached) slides back like stock's down
        // path; a transition that failed inside the GPC stage takes stock's plain recovery
        // (route, mux, disable), as the replay's `native_no_completion` case does.
        if saved.stage > Stage::Gpc {
            slide_gpc_to_entry(io, saved, &mut delay_us)?;
        }
        change(io, GPC_SOURCE, SOURCE_PLL, 0)?;
        change(io, MUX, GPC_MUX_BIT, 0)?;
        check(io, MUX, GPC_MUX_BIT, 0)?;
        check(io, GPC_SOURCE, u32::MAX, 3)?;
        check(io, GPC_DIVIDER, u32::MAX, saved.board.gpc_divider)?;
        change(io, GPC_UPDATE, UPDATE_TRIGGER | UPDATE_SETUP, 0)?;
        change(io, GPC_DETECTOR_CONTROL, DETECTOR_WRITE_ENABLE, 0)?;
        check(io, GPC_UPDATE, UPDATE_TRIGGER | UPDATE_SETUP, 0)?;
        check(io, GPC_DETECTOR_CONTROL, DETECTOR_WRITE_ENABLE, 0)?;
        disable_pll(io, GPC_PLL, &mut delay_us)?;
    }
    check(io, MUX, GPC_MUX_BIT | HUBK07_MUX_BIT, 0)?;
    check(io, GPC_SOURCE, u32::MAX, 3)?;
    check(io, GPC_DIVIDER, u32::MAX, saved.board.gpc_divider)?;
    check(io, HUBK07_SOURCE, u32::MAX, saved.board.hubk07_source)?;
    check(io, HUBK07_DIVIDER, u32::MAX, saved.board.hub_divider)?;
    check(io, HUBK06_SOURCE, u32::MAX, saved.hubk06_source)?;
    check(io, HUBK06_DIVIDER, u32::MAX, saved.hubk06_divider)?;
    set_voltage(io, saved.entry_duty, &mut delay_us)
}

#[cfg(test)]
#[path = "gm107_p0_boost_tests.rs"]
mod tests;
