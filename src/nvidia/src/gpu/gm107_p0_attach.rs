//! Session attachment of the GM107 graphics clock boost (`gm107_p0_boost`): at most one boost
//! when a runtime session starts and at most one restore when it ends.
//!
//! This module decides only when the two library calls run and records what they reported.
//! The board rule, the entry-state admission and the read-back checks stay in
//! `boost_gm107_p0` / `restore_gm107_p0`; nothing here repeats them. The caller owns the
//! register backend exclusively from `start` until `stop` or `no_access`.
//!
//! The saved entry state is given up only by a confirmed restore. After a failed restore or
//! an unreachable device the caller takes it back with `take_saved`, keeps it for the same
//! device and hands it to the next session's `new`. That session must call `stop` before
//! `start`: one restore attempt, whether or not the boost is enabled now, and a failure
//! refuses the session. Each failure ends the attempts of its session.
//!
//! The kept state is restoration data only while the hardware state that produced it is still
//! there (`restore_gm107_p0`: "uninterrupted ownership"). The caller names that span with an
//! epoch: a number that changes whenever the device may have been reset or powered down
//! (suspend, lost-device revocation, bus or slot reset). `new` compares the epoch kept with
//! the state against the current one. If they differ the state is no longer restoration
//! data: it is never written to the device and never reported as restored.
//!
//! A changed epoch says only that the kept state is invalid. It does not say that the device
//! was reset: a revocation that was later cleared changes the epoch too, and the clocks may
//! still be boosted. So the session owes a verification instead (`verify`): the library's
//! read-only entry-state admission. If it passes, the clocks are confirmed not boosted and
//! the stale state is dropped (`State::Invalidated`). If it fails or the registers cannot be
//! reached, the clock state is not known (`State::Unverified`): a failure that refuses the
//! session like a failed restore, and the stale state is kept, still under its old epoch, so
//! that every later session owes the verification again.
//!
//! A restore is a duty of every session that activates the engines of the device, including
//! one that will not boost (parameter off, or a direct diagnostic open by the owner). Only
//! `enabled` decides whether a session may start a new boost.
//!
//! Order within a session. The kept state of an earlier session is resolved (restored, or
//! verified when stale) by `resolve` / `resolve_without_access` BEFORE the session brings up
//! any engine, and an unresolved state refuses the session there. The boost of the session
//! itself starts later, where the session is ready for clients. The two steps are separate
//! entry points on purpose: an `Attachment` made by `new` never holds an earlier session's
//! state, so the later step cannot restore or verify one.
//!
//! Limits: the kept state exists only in memory, for as long as the caller keeps it. It is
//! lost when the device's driver state is freed (device removal, module unload), on a
//! surprise removal, and on host power loss or panic. A session that never ends never reaches
//! its restore.

use super::gm107_p0_boost::{
    boost_gm107_p0, restore_gm107_p0, verify_gm107_p0_entry, BoostError, ClockError,
    SavedGraphicsClock,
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
    /// A restore failed. The clock state is not known; the saved entry state is kept.
    RestoreFailed = 6,
    /// The device could not be reached for a restore: no register was touched, the boost was
    /// not restored by this driver and the saved entry state is kept.
    Lost = 7,
    /// The entry state kept from an earlier session was invalid (the device may have been
    /// reset or powered down since) and was dropped without being written. Nothing was
    /// restored by this driver; a read-only check confirmed that the device presents an
    /// admitted entry state, so the clocks are not boosted.
    Invalidated = 8,
    /// The kept entry state is invalid and the read-only check did not confirm an admitted
    /// entry state, or could not run. Nothing was written. The clock state is not known and
    /// the stale state is kept so that the next session checks again.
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

/// An entry state that is not confirmed restored, with the epoch of the hardware state that
/// produced it.
#[derive(Debug)]
pub struct Retained {
    pub saved: SavedGraphicsClock,
    pub epoch: u64,
}

/// One session's boost: the enable decision, the saved entry state and the last outcome.
#[derive(Debug)]
pub struct Attachment {
    enabled: bool,
    /// The epoch of this session: a state saved or kept here belongs to it.
    epoch: u64,
    state: State,
    saved: Option<SavedGraphicsClock>,
    /// A kept state from another epoch: never restoration data, only the record that a
    /// verification is owed. It keeps its own epoch.
    stale: Option<Retained>,
    cause: Option<ClockError>,
    /// `start` has run its boost.
    started: bool,
    /// A restore failed or was given up in this session: no further attempt here.
    spent: bool,
}

impl Attachment {
    /// The boost of one session, after `resolve` has cleared any earlier state. `epoch` is
    /// the device's current epoch (see the module text).
    pub fn new(enabled: bool, epoch: u64) -> Self {
        Self::with_retained(enabled, None, epoch)
    }

    /// `retained` is the entry state an earlier session of the same device could not
    /// restore, if any. A retained state from another epoch never reaches a register: it
    /// owes `verify` instead of a restore. Only `resolve` builds this outside tests.
    pub(crate) fn with_retained(enabled: bool, retained: Option<Retained>, epoch: u64) -> Self {
        let (saved, stale) = match retained {
            Some(kept) if kept.epoch == epoch => (Some(kept.saved), None),
            other => (None, other),
        };
        Self {
            enabled,
            epoch,
            state: State::Off,
            saved,
            stale,
            cause: None,
            started: false,
            spent: false,
        }
    }

    pub const fn state(&self) -> State {
        self.state
    }

    /// The register failure behind `Refused`, `Recovered`, `Unrecovered` or `RestoreFailed`.
    pub const fn cause(&self) -> Option<ClockError> {
        self.cause
    }

    /// `start` would run the boost: enabled, not yet started, no restore or verification
    /// outstanding and no failure in this session.
    pub const fn wants_start(&self) -> bool {
        self.enabled
            && !self.started
            && self.saved.is_none()
            && self.stale.is_none()
            && !self.state.is_failure()
    }

    /// `verify` would run: a kept state from another epoch is held and this session has not
    /// failed its verification yet.
    pub const fn verification_due(&self) -> bool {
        self.stale.is_some() && !self.spent
    }

    /// Runs the read-only entry-state check once if `verification_due`. A pass drops the
    /// stale state; a failure keeps it and ends the attempts of this session. Nothing is
    /// written either way.
    pub fn verify(&mut self, io: &mut impl RegisterIo, device_id: u16, subsystem_id: u32) -> State {
        if !self.verification_due() {
            return self.state;
        }
        match verify_gm107_p0_entry(io, device_id, subsystem_id) {
            Ok(()) => {
                self.stale = None;
                self.cause = None;
                self.state = State::Invalidated;
            }
            Err(cause) => {
                self.cause = Some(cause);
                self.spent = true;
                self.state = State::Unverified;
            }
        }
        self.state
    }

    /// `stop` would run a restore: a saved entry state is held and this session has not
    /// failed or given up a restore yet.
    pub const fn restore_due(&self) -> bool {
        self.saved.is_some() && !self.spent
    }

    /// Hands the saved entry state back to the caller when the session ends. `Some` only
    /// while the entry state is not confirmed restored or, for a stale state, not confirmed
    /// absent. A state saved or restorable in this session carries this session's epoch; a
    /// stale state keeps its own, so it never becomes restoration data again.
    pub fn take_saved(&mut self) -> Option<Retained> {
        let epoch = self.epoch;
        self.stale
            .take()
            .or_else(|| self.saved.take().map(|saved| Retained { saved, epoch }))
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

    /// The registers cannot be reached (device removed, bus lost, access revoked). A due
    /// restore is given up for this session without any register access and its saved state
    /// is kept; a boost that has not started will not.
    pub fn no_access(&mut self) -> State {
        if self.verification_due() {
            self.spent = true;
            self.state = State::Unverified;
        } else if self.restore_due() {
            self.spent = true;
            self.state = State::Lost;
        } else if self.wants_start() {
            self.started = true;
            self.state = State::Refused;
        }
        self.state
    }
}

/// The outcome of resolving an earlier session's kept state.
#[derive(Debug)]
pub struct Resolution {
    pub state: State,
    pub cause: Option<ClockError>,
    /// `Some` while the state is not resolved: keep it for the device and refuse the session.
    pub kept: Option<Retained>,
}

impl Resolution {
    fn of(mut attachment: Attachment) -> Self {
        Self {
            state: attachment.state,
            cause: attachment.cause,
            kept: attachment.take_saved(),
        }
    }
}

/// Resolves the state an earlier session of the device kept, before this session brings up
/// any engine: one restore if the state belongs to the current epoch, the read-only check if
/// it is stale. Never starts a boost. `kept` is `None` and the state is not a failure exactly
/// when the session may go on.
pub fn resolve(
    retained: Retained,
    epoch: u64,
    io: &mut impl RegisterIo,
    device_id: u16,
    subsystem_id: u32,
    delay_us: impl FnMut(u32),
) -> Resolution {
    let mut attachment = Attachment::with_retained(false, Some(retained), epoch);
    if attachment.restore_due() {
        attachment.stop(io, delay_us);
    } else {
        attachment.verify(io, device_id, subsystem_id);
    }
    Resolution::of(attachment)
}

/// `resolve` for a device whose registers cannot be reached: nothing is touched, the state is
/// kept and the outcome is a failure.
pub fn resolve_without_access(retained: Retained, epoch: u64) -> Resolution {
    let mut attachment = Attachment::with_retained(false, Some(retained), epoch);
    attachment.no_access();
    Resolution::of(attachment)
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
