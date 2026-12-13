//! Session attachment of the GM107 graphics clock boost (`gm107_p0_boost`): at most one boost
//! when a runtime session starts and at most one restore when it ends, plus the thermal hold
//! below.
//!
//! This module decides only when the two library calls run and records what they reported.
//! The board rule, the entry-state admission and the read-back checks stay in
//! `boost_gm107_p0` / `restore_gm107_p0`; nothing here repeats them. The caller owns the
//! register backend exclusively from `start` until `stop` or `no_access`.
//!
//! The saved entry state lives in the session's `Attachment` and nowhere else. It is used
//! for one restore when that session ends, while the session still owns the hardware state
//! that produced it (`restore_gm107_p0`: "uninterrupted ownership"). It is never kept for,
//! or written by, a later session.
//!
//! When a session ends without a confirmed restore (a failed restore, or a device that could
//! not be reached), `ends_unconfirmed` is true and the saved state is dropped. The caller
//! records only that fact for the device. The next bring-up of the device must then pass
//! `verify_unconfirmed` BEFORE it brings up any engine: the library's read-only entry-state
//! admission, which writes nothing.
//! - It passes: the clocks are confirmed not boosted (`State::Verified`). The caller clears
//!   its record. Nothing was restored by this driver.
//! - It fails, or the registers cannot be reached: the clock state is not known
//!   (`State::Unverified`). The caller keeps its record and refuses the bring-up, and every
//!   later bring-up owes the check again.
//!
//! This is a deliberate limit on automatic recovery. The driver does not retry a failed
//! restore in a later session: the device may have been reset or powered down in between,
//! and a saved state must not be written to hardware it no longer describes. A device whose
//! restore failed stays refused until it presents an admitted entry state by itself (for
//! example after a reset that this check then confirms). Nothing here claims that the device
//! was reset or recovered: only the read-back decides.
//!
//! The check is a duty of every bring-up of the device, including one that will not boost
//! (parameter off, or a direct diagnostic open by the owner). Only `enabled` decides whether
//! a session may start a new boost.
//!
//! Thermal hold (`thermal_tick`): a safety net of this driver, not a policy derived from stock.
//! The boost has no other thermal limit, and a laptop board heats steadily under it (M2000M:
//! 93 C within three minutes of training, rising). At `THERMAL_HOLD_ENTER_C` (the GPU target
//! temperature stock reports for the M2000M) a boosted session runs its restore early; at
//! `THERMAL_HOLD_EXIT_C` it boosts again through the same library calls. A boosted session
//! without a usable reading is treated as hot. A restore or boost that is not confirmed leaves
//! the attachment in its failure state: no further hold transition, and the end of the session
//! handles it like any other failure. The hold never ends the session itself.
//!
//! Sources of the limits: 92 C is the "GPU Target Temperature" stock 580.196.07 reports for the
//! Quadro M2000M (`nvidia-smi -q -d TEMPERATURE`, [O]); 85 C is a hysteresis of this driver. Both
//! apply to every board in the profile table.
//!
//! Known difference between restore and entry: a restore under the hold returns to the entry
//! state of the latest admission (the voltage duty read then), which on the M2000M can differ
//! from the first one in the GPC PLL control bit the profile does not compare
//! (`gpc_pll_entry_mask`).
//!
//! Limits: the caller's record exists only in memory. It is lost when the device's driver
//! state is freed (device removal, module unload), on a surprise removal, and on host power
//! loss or panic; losing the record does not restore or verify the hardware. A session that
//! never ends never reaches its restore.

use super::gm107_p0_boost::{
    boost_gm107_p0, restore_gm107_p0, verify_gm107_p0_entry, BoostError, ClockError,
    SavedGraphicsClock,
};
use super::registers::RegisterIo;
use super::thermal_power::NvTemp;

/// A boosted session restores its entry state at this temperature (whole degrees C).
pub const THERMAL_HOLD_ENTER_C: i32 = 92;
/// A session held for temperature boosts again at or below this temperature.
pub const THERMAL_HOLD_EXIT_C: i32 = 85;

/// What the attachment last did. The discriminants index the state names of
/// `nv_rs_gm107_p0_boost_log` (`kernel-open/nvidia/gpu_owner.c`).
#[repr(u32)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// Not enabled, or not started: no register was read or written.
    Off = 0,
    /// Enabled, not boosted, nothing written: the library refused the board or its entry
    /// state, or the registers could not be reached. The clock is as it was found.
    Refused = 1,
    /// The transition failed and the library confirmed the entry routes and voltage again.
    Recovered = 2,
    /// The transition failed and its recovery was not confirmed. The clock state is not
    /// known; one more restore runs when the session ends.
    Unrecovered = 3,
    /// Boosted and verified by read-back. The entry state is saved for the restore.
    Boosted = 4,
    /// The entry state was restored and verified by read-back.
    Restored = 5,
    /// A restore failed. The clock state is not known.
    RestoreFailed = 6,
    /// The device could not be reached for a restore: no register was touched and the boost
    /// was not restored by this driver.
    Lost = 7,
    /// An earlier session ended without a confirmed restore, and the read-only check now
    /// confirmed that the device presents an admitted entry state: the clocks are not
    /// boosted. Nothing was written or restored by this driver.
    Verified = 8,
    /// An earlier session ended without a confirmed restore, and the read-only check did not
    /// confirm an admitted entry state, or could not run. Nothing was written. The clock
    /// state is not known.
    Unverified = 9,
}

impl State {
    /// The clock state is not confirmed to be the entry state or the boosted state.
    pub const fn is_failure(self) -> bool {
        matches!(
            self,
            Self::Unrecovered | Self::RestoreFailed | Self::Lost | Self::Unverified
        )
    }
}

/// One session's boost: the enable decision, the saved entry state and the last outcome.
#[derive(Debug)]
pub struct Attachment {
    enabled: bool,
    state: State,
    saved: Option<SavedGraphicsClock>,
    cause: Option<ClockError>,
    /// `start` has run its boost.
    started: bool,
    /// A restore failed or was given up in this session: no further attempt.
    spent: bool,
    /// The thermal hold restored the entry state; `thermal_tick` boosts again once cool.
    held: bool,
}

impl Attachment {
    pub const fn new(enabled: bool) -> Self {
        Self {
            enabled,
            state: State::Off,
            saved: None,
            cause: None,
            started: false,
            spent: false,
            held: false,
        }
    }

    pub const fn state(&self) -> State {
        self.state
    }

    /// The register failure behind `Refused`, `Recovered`, `Unrecovered` or `RestoreFailed`.
    pub const fn cause(&self) -> Option<ClockError> {
        self.cause
    }

    /// `start` would run the boost: enabled, not yet started, no restore outstanding and no
    /// failure in this session.
    pub const fn wants_start(&self) -> bool {
        self.enabled && !self.started && self.saved.is_none() && !self.state.is_failure()
    }

    /// `stop` would run a restore: a saved entry state is held and this session has not
    /// failed or given up a restore yet.
    pub const fn restore_due(&self) -> bool {
        self.saved.is_some() && !self.spent
    }

    /// The session holds an entry state that is not confirmed restored. True at the end of
    /// a session means the device needs `verify_unconfirmed` before its next bring-up; the
    /// saved state itself is dropped with this `Attachment` and never used again.
    pub const fn ends_unconfirmed(&self) -> bool {
        self.saved.is_some()
    }

    /// Runs the boost once. Does nothing when not enabled, already started, or while a restore
    /// is outstanding or has failed. Pass the PCI identity of the device behind `io`, as
    /// `boost_gm107_p0` takes it.
    pub fn start(
        &mut self,
        io: &mut impl RegisterIo,
        device_id: u16,
        subsystem_id: u32,
        delay_us: impl FnMut(u32),
    ) -> State {
        if !self.wants_start() {
            return self.state;
        }
        self.started = true;
        match boost_gm107_p0(io, device_id, subsystem_id, delay_us) {
            Ok(saved) => {
                self.saved = Some(saved);
                self.state = State::Boosted;
            }
            Err(BoostError::Preflight(cause)) => {
                self.cause = Some(cause);
                self.state = State::Refused;
            }
            Err(BoostError::Transition {
                cause,
                recovery: Ok(()),
            }) => {
                self.cause = Some(cause);
                self.state = State::Recovered;
            }
            Err(BoostError::Transition {
                recovery: Err(failed),
                ..
            }) => {
                self.cause = Some(failed.cause);
                self.saved = Some(failed.saved);
                self.state = State::Unrecovered;
            }
        }
        self.state
    }

    /// Runs one restore if `restore_due`. A confirmed restore gives up the saved state; a
    /// failed one keeps it and ends the attempts of this session.
    pub fn stop(&mut self, io: &mut impl RegisterIo, delay_us: impl FnMut(u32)) -> State {
        if !self.restore_due() {
            return self.state;
        }
        if let Some(saved) = self.saved.take() {
            match restore_gm107_p0(io, saved, delay_us) {
                Ok(()) => {
                    self.cause = None;
                    self.state = State::Restored;
                }
                Err(failed) => {
                    self.cause = Some(failed.cause);
                    self.saved = Some(failed.saved);
                    self.spent = true;
                    self.state = State::RestoreFailed;
                }
            }
        }
        self.state
    }

    /// One thermal-hold decision for a reading of the device behind `io`. A boosted session at
    /// `THERMAL_HOLD_ENTER_C` or above, or without a usable reading (`None`), runs its restore;
    /// a held session with a reading at `THERMAL_HOLD_EXIT_C` or below runs the boost again.
    /// Returns true when either ran: the new `state` and `cause` then report its outcome.
    pub fn thermal_tick(
        &mut self,
        io: &mut impl RegisterIo,
        temp: Option<NvTemp>,
        device_id: u16,
        subsystem_id: u32,
        delay_us: impl FnMut(u32),
    ) -> bool {
        let celsius = temp.map(NvTemp::whole_celsius);
        if self.state == State::Boosted && celsius.is_none_or(|c| c >= THERMAL_HOLD_ENTER_C) {
            self.held = self.stop(io, delay_us) == State::Restored;
            return true;
        }
        if self.held
            && self.state == State::Restored
            && celsius.is_some_and(|c| c <= THERMAL_HOLD_EXIT_C)
        {
            self.held = false;
            self.started = false;
            self.start(io, device_id, subsystem_id, delay_us);
            return true;
        }
        false
    }

    /// The thermal hold has restored the entry state and waits to boost again.
    pub const fn held(&self) -> bool {
        self.held
    }

    /// The registers cannot be reached (device removed, bus lost, access revoked). A due
    /// restore is given up for this session without any register access; a boost that has not
    /// started will not.
    pub fn no_access(&mut self) -> State {
        if self.restore_due() {
            self.spent = true;
            self.state = State::Lost;
        } else if self.wants_start() {
            self.started = true;
            self.state = State::Refused;
        }
        self.state
    }
}

/// The read-only check a device owes before a bring-up when an earlier session ended without
/// a confirmed restore (`ends_unconfirmed`). Writes nothing and never boosts. Returns
/// `State::Verified` with no cause when the device presents an admitted entry state, else
/// `State::Unverified` with the first failed read-back. A device whose registers cannot be
/// reached is `State::Unverified` without calling this.
pub fn verify_unconfirmed(
    io: &mut impl RegisterIo,
    device_id: u16,
    subsystem_id: u32,
) -> (State, Option<ClockError>) {
    match verify_gm107_p0_entry(io, device_id, subsystem_id) {
        Ok(()) => (State::Verified, None),
        Err(cause) => (State::Unverified, Some(cause)),
    }
}

/// `[kind, offset, value]` of a register failure for the kernel log: kind 1 = unsupported
/// board, 2 = register access error (value is the status), 3 = unexpected read-back,
/// 4 = timeout. All zero without a cause.
pub fn cause_words(cause: Option<ClockError>) -> [u32; 3] {
    match cause {
        None => [0; 3],
        Some(ClockError::UnsupportedBoard) => [1, 0, 0],
        Some(ClockError::Register { offset, status }) => [2, offset, status.0],
        Some(ClockError::Readback { offset, value }) => [3, offset, value],
        Some(ClockError::Timeout { offset }) => [4, offset, 0],
    }
}
