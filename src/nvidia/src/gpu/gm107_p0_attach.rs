//! Session attachment of the GM107 graphics clock boost (`gm107_p0_boost`): at most one boost
//! when a runtime session starts and at most one restore when it ends.
//!
//! This module decides only when the two library calls run and records what they reported.
//! The board rule, the entry-state admission and the read-back checks stay in
//! `boost_gm107_p0` / `restore_gm107_p0`; nothing here repeats them. The caller owns the
//! register backend exclusively from `start` until `stop` or `no_access`.

use super::gm107_p0_boost::{
    boost_gm107_p0, restore_gm107_p0, BoostError, ClockError, SavedGraphicsClock,
};
use super::registers::RegisterIo;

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
    /// The one restore of this session failed. The clock state is not known.
    RestoreFailed = 6,
    /// The device could not be reached when the session ended: no register was touched and
    /// the boost was not restored by this driver.
    Lost = 7,
}

impl State {
    /// The clock state is not confirmed to be the entry state or the boosted state.
    pub const fn is_failure(self) -> bool {
        matches!(self, Self::Unrecovered | Self::RestoreFailed | Self::Lost)
    }
}

/// One session's boost: the enable decision, the saved entry state and the last outcome.
#[derive(Debug)]
pub struct Attachment {
    enabled: bool,
    state: State,
    saved: Option<SavedGraphicsClock>,
    cause: Option<ClockError>,
}

impl Attachment {
    pub const fn new(enabled: bool) -> Self {
        Self {
            enabled,
            state: State::Off,
            saved: None,
            cause: None,
        }
    }

    pub const fn state(&self) -> State {
        self.state
    }

    /// The register failure behind `Refused`, `Recovered`, `Unrecovered` or `RestoreFailed`.
    pub const fn cause(&self) -> Option<ClockError> {
        self.cause
    }

    /// `start` would run the boost: enabled and not yet started.
    pub const fn wants_start(&self) -> bool {
        self.enabled && matches!(self.state, State::Off)
    }

    /// A saved entry state is waiting for its restore.
    pub const fn holds_saved(&self) -> bool {
        self.saved.is_some()
    }

    /// Runs the boost once. Does nothing when not enabled or already started. Pass the PCI
    /// identity of the device behind `io`, as `boost_gm107_p0` takes it.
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

    /// Runs the restore once, if a saved entry state is waiting. The saved state is given up
    /// whether the restore succeeds or not: a later call does nothing.
    pub fn stop(&mut self, io: &mut impl RegisterIo, delay_us: impl FnMut(u32)) -> State {
        if let Some(saved) = self.saved.take() {
            match restore_gm107_p0(io, saved, delay_us) {
                Ok(()) => self.state = State::Restored,
                Err(failed) => {
                    self.cause = Some(failed.cause);
                    self.state = State::RestoreFailed;
                }
            }
        }
        self.state
    }

    /// The registers cannot be reached (device removed, bus lost, access revoked). A waiting
    /// restore is given up without any register access; a boost that has not started will not.
    pub fn no_access(&mut self) -> State {
        if self.saved.take().is_some() {
            self.state = State::Lost;
        } else if self.wants_start() {
            self.state = State::Refused;
        }
        self.state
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
