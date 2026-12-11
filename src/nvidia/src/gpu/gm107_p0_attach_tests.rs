// Session attachment (`gm107_p0_attach`), on the register mock of the transition tests.

use super::*;
use crate::gpu::gm107_p0_attach::{
    cause_words, resolve, resolve_without_access, Attachment, Retained, State,
};

const DEVICE: u16 = 0x1380;
const SUBSYSTEM: u32 = 0x3751_3842;
/// The device epoch of a test's sessions unless it says otherwise.
const EPOCH: u64 = 7;

fn started(io: &mut Io) -> Attachment {
    let mut attachment = Attachment::new(true, EPOCH);
    attachment.start(io, DEVICE, SUBSYSTEM, |_| {});
    attachment
}

/// A boosted session with the event log cleared.
fn boosted_session() -> (Io, Attachment) {
    let mut io = Io::default();
    let attachment = started(&mut io);
    assert_eq!(attachment.state(), State::Boosted);
    assert_eq!(io.regs[&PWM_DUTY], BOOST_DUTY);
    io.events.clear();
    (io, attachment)
}

#[test]
fn off_by_default_never_touches_a_register() {
    let mut io = Io::default();
    let mut attachment = Attachment::new(false, EPOCH);
    assert!(!attachment.wants_start());
    assert_eq!(
        attachment.start(&mut io, DEVICE, SUBSYSTEM, |_| {}),
        State::Off
    );
    assert!(!attachment.restore_due());
    assert_eq!(attachment.stop(&mut io, |_| {}), State::Off);
    assert_eq!(attachment.no_access(), State::Off);
    assert!(io.events.is_empty());
    assert_eq!(cause_words(attachment.cause()), [0; 3]);
}

#[test]
fn another_board_is_refused_by_the_library_without_register_access() {
    for (device, subsystem) in [(0x1380, 0x3751_1043), (0x13bc, SUBSYSTEM), (0x1b06, 0)] {
        let mut io = Io::default();
        let mut attachment = Attachment::new(true, EPOCH);
        assert_eq!(
            attachment.start(&mut io, device, subsystem, |_| {}),
            State::Refused
        );
        assert_eq!(attachment.cause(), Some(ClockError::UnsupportedBoard));
        assert_eq!(cause_words(attachment.cause()), [1, 0, 0]);
        assert!(!attachment.state().is_failure());
        assert!(!attachment.restore_due());
        assert_eq!(attachment.stop(&mut io, |_| {}), State::Refused);
        assert!(io.events.is_empty());
    }
}

#[test]
fn an_unqualified_entry_state_is_refused_without_a_write() {
    let mut io = Io::default();
    io.regs.insert(GPC_COEFF, 0x21308);
    let mut attachment = started(&mut io);
    assert_eq!(attachment.state(), State::Refused);
    assert_eq!(cause_words(attachment.cause()), [3, GPC_COEFF, 0x21308]);
    assert_eq!(attachment.stop(&mut io, |_| {}), State::Refused);
    assert!(writes(&io).is_empty());
    assert_fallback(&io);
}

#[test]
fn a_session_boosts_once() {
    let (mut io, mut attachment) = boosted_session();
    assert!(!attachment.wants_start());
    assert!(attachment.restore_due());
    assert_eq!(
        attachment.start(&mut io, DEVICE, SUBSYSTEM, |_| {}),
        State::Boosted
    );
    assert!(io.events.is_empty());
}

/// Every exit of a session ends in `stop` or `no_access`; whichever comes first is the only one
/// that acts.
#[test]
fn the_restore_runs_exactly_once() {
    let (clean, _) = clean_restore();
    let clean: Vec<_> = clean.into_iter().map(|(_, write)| write).collect();

    let (mut io, mut attachment) = boosted_session();
    assert_eq!(attachment.stop(&mut io, |_| {}), State::Restored);
    assert!(!attachment.state().is_failure());
    assert_eq!(writes(&io), clean);
    assert_fallback(&io);
    io.events.clear();
    assert_eq!(attachment.stop(&mut io, |_| {}), State::Restored);
    assert_eq!(attachment.no_access(), State::Restored);
    assert_eq!(
        attachment.start(&mut io, DEVICE, SUBSYSTEM, |_| {}),
        State::Restored
    );
    assert!(io.events.is_empty());
    // A confirmed restore clears the saved state.
    assert!(attachment.take_saved().is_none());
}

/// A boosted session whose restore failed at `MUX`: the mock with the fault removed and the
/// state the device keeps for its next session.
fn failed_session() -> (Io, Option<Retained>) {
    let (mut io, mut attachment) = boosted_session();
    io.drop_write = Some((MUX, 1));
    assert_eq!(attachment.stop(&mut io, |_| {}), State::RestoreFailed);
    io.drop_write = None;
    io.events.clear();
    let retained = attachment.take_saved();
    assert!(retained.is_some());
    (io, retained)
}

/// Session start as the kernel glue runs it: the outstanding restore, then the boost.
fn next_session(io: &mut Io, enabled: bool, retained: Option<Retained>) -> Attachment {
    let mut attachment = Attachment::with_retained(enabled, retained, EPOCH);
    if attachment.restore_due() {
        attachment.stop(io, |_| {});
    }
    attachment.start(io, DEVICE, SUBSYSTEM, |_| {});
    attachment
}

#[test]
fn the_next_session_restores_first_and_then_boosts() {
    let (mut io, retained) = failed_session();
    let mut attachment = next_session(&mut io, true, retained);
    assert_eq!(attachment.state(), State::Boosted);
    let all = writes(&io);
    let restored = all
        .iter()
        .position(|&write| write == (PWM_DUTY, PWM_PENDING | BOOT_DUTY))
        .unwrap();
    let boosted = all
        .iter()
        .position(|&write| write == (PWM_DUTY, PWM_PENDING | BOOST_DUTY))
        .unwrap();
    assert!(restored < boosted);
    assert_eq!(attachment.stop(&mut io, |_| {}), State::Restored);
    assert_fallback(&io);
    assert!(attachment.take_saved().is_none());
}

#[test]
fn the_next_session_restores_even_with_the_boost_off() {
    let (mut io, retained) = failed_session();
    let mut attachment = next_session(&mut io, false, retained);
    assert_eq!(attachment.state(), State::Restored);
    assert!(!attachment.state().is_failure());
    assert_fallback(&io);
    assert!(attachment.take_saved().is_none());
    io.events.clear();
    assert_eq!(attachment.stop(&mut io, |_| {}), State::Restored);
    assert!(io.events.is_empty());
}

#[test]
fn a_failed_retry_refuses_the_session_and_keeps_the_state() {
    let (mut io, retained) = failed_session();
    io.drop_write = Some((MUX, 1));
    let mut attachment = next_session(&mut io, true, retained);
    assert_eq!(attachment.state(), State::RestoreFailed);
    assert!(attachment.state().is_failure());
    // No boost was written, and the teardown of the refused session does not try again.
    assert!(!writes(&io).contains(&(PWM_DUTY, PWM_PENDING | BOOST_DUTY)));
    io.events.clear();
    assert!(!attachment.restore_due());
    assert_eq!(attachment.stop(&mut io, |_| {}), State::RestoreFailed);
    assert!(io.events.is_empty());

    // The state survives for a third session, which restores and clears it.
    io.drop_write = None;
    let mut attachment = next_session(&mut io, false, attachment.take_saved());
    assert_eq!(attachment.state(), State::Restored);
    assert_fallback(&io);
    assert!(attachment.take_saved().is_none());
}

#[test]
fn a_lost_device_at_the_next_start_keeps_the_state_without_register_access() {
    let (mut io, retained) = failed_session();
    let mut attachment = Attachment::with_retained(true, retained, EPOCH);
    assert_eq!(attachment.no_access(), State::Lost);
    assert!(attachment.state().is_failure());
    assert_eq!(
        attachment.start(&mut io, DEVICE, SUBSYSTEM, |_| {}),
        State::Lost
    );
    assert_eq!(attachment.stop(&mut io, |_| {}), State::Lost);
    assert!(io.events.is_empty());
    assert!(attachment.take_saved().is_some());
}

#[test]
fn a_failed_restore_is_recorded_and_not_repeated() {
    let (mut io, mut attachment) = boosted_session();
    io.drop_write = Some((MUX, 1));
    assert_eq!(attachment.stop(&mut io, |_| {}), State::RestoreFailed);
    assert!(attachment.state().is_failure());
    assert_ne!(attachment.state(), State::Restored);
    assert_eq!(
        attachment.cause(),
        Some(ClockError::Readback {
            offset: MUX,
            value: 5
        })
    );
    assert_eq!(cause_words(attachment.cause()), [3, MUX, 5]);
    // The library leaves the raised voltage in place when the routes are not confirmed.
    assert_eq!(io.regs[&PWM_DUTY], BOOST_DUTY);

    io.drop_write = None;
    io.events.clear();
    assert!(!attachment.restore_due());
    assert_eq!(attachment.stop(&mut io, |_| {}), State::RestoreFailed);
    assert_eq!(attachment.no_access(), State::RestoreFailed);
    assert!(io.events.is_empty());
    // The saved state is kept for the device's next session.
    assert!(attachment.take_saved().is_some());
}

#[test]
fn a_lost_device_gets_no_register_access() {
    let (mut io, mut attachment) = boosted_session();
    assert_eq!(attachment.no_access(), State::Lost);
    assert!(attachment.state().is_failure());
    assert!(!attachment.restore_due());
    assert_eq!(attachment.stop(&mut io, |_| {}), State::Lost);
    assert!(io.events.is_empty());
    assert!(attachment.take_saved().is_some());

    // Before the boost: nothing is started later either.
    let mut attachment = Attachment::new(true, EPOCH);
    assert_eq!(attachment.no_access(), State::Refused);
    assert_eq!(
        attachment.start(&mut io, DEVICE, SUBSYSTEM, |_| {}),
        State::Refused
    );
    assert!(io.events.is_empty());
}

#[test]
fn a_failed_transition_that_recovered_leaves_nothing_to_restore() {
    let mut io = Io {
        unlocked: Some(GPC_PLL),
        ..Io::default()
    };
    let mut attachment = started(&mut io);
    assert_eq!(attachment.state(), State::Recovered);
    assert!(!attachment.state().is_failure());
    assert_eq!(cause_words(attachment.cause()), [4, GPC_PLL, 0]);
    assert_fallback(&io);
    io.events.clear();
    assert_eq!(attachment.stop(&mut io, |_| {}), State::Recovered);
    assert!(io.events.is_empty());
}

#[test]
fn an_unrecovered_transition_is_a_failure_and_restores_once_at_the_end() {
    let mut io = Io {
        completion: 0,
        drop_write: Some((MUX, 0)),
        ..Io::default()
    };
    let mut attachment = started(&mut io);
    assert_eq!(attachment.state(), State::Unrecovered);
    assert!(attachment.state().is_failure());
    assert_eq!(cause_words(attachment.cause()), [3, MUX, 1]);
    assert!(attachment.restore_due());

    io.drop_write = None;
    assert_eq!(attachment.stop(&mut io, |_| {}), State::Restored);
    assert_fallback(&io);
    io.events.clear();
    assert_eq!(attachment.stop(&mut io, |_| {}), State::Restored);
    assert!(io.events.is_empty());
}

#[test]
fn a_register_access_error_reports_its_status() {
    let mut io = Io {
        fail_read: Some(1),
        ..Io::default()
    };
    let attachment = started(&mut io);
    assert_eq!(attachment.state(), State::Refused);
    assert_eq!(
        cause_words(attachment.cause()),
        [2, BOOT0, NvStatus::INVALID_ARGUMENT.0]
    );
}

// The kept state is restoration data only within the epoch that produced it.

#[test]
fn a_kept_state_carries_the_epoch_of_its_session() {
    let (_, retained) = failed_session();
    assert_eq!(retained.unwrap().epoch, EPOCH);
}

/// The first session of a later epoch as the kernel glue runs it: no restore is due, the
/// verification is, then the boost.
fn session_after_epoch_change(
    io: &mut Io,
    enabled: bool,
    retained: Option<Retained>,
) -> Attachment {
    let mut attachment = Attachment::with_retained(enabled, retained, EPOCH + 1);
    assert!(!attachment.restore_due());
    assert!(attachment.verification_due());
    assert!(!attachment.wants_start());
    attachment.verify(io, DEVICE, SUBSYSTEM);
    attachment.start(io, DEVICE, SUBSYSTEM, |_| {});
    attachment
}

#[test]
fn a_stale_state_is_never_written_and_a_verified_entry_state_drops_it() {
    // The device was reset and presents the admitted entry state.
    let (_, retained) = failed_session();
    let mut io = Io::default();
    let mut attachment = session_after_epoch_change(&mut io, false, retained);
    assert_eq!(attachment.state(), State::Invalidated);
    assert!(!attachment.state().is_failure());
    assert!(writes(&io).is_empty());
    assert!(attachment.take_saved().is_none());
    // A restore is never reported for it.
    assert_eq!(attachment.stop(&mut io, |_| {}), State::Invalidated);
    assert!(writes(&io).is_empty());
}

#[test]
fn a_changed_epoch_without_a_reset_is_not_treated_as_recovered() {
    // A revocation was cleared and the device is still as the failed restore left it: the
    // epoch changed, the clocks did not. Nothing is written, the session is a failure, and
    // the record survives under its old epoch for every later session.
    for enabled in [false, true] {
        let (mut io, retained) = failed_session();
        let mut attachment = session_after_epoch_change(&mut io, enabled, retained);
        assert_eq!(attachment.state(), State::Unverified);
        assert!(attachment.state().is_failure());
        assert_eq!(cause_words(attachment.cause())[0], 3);
        assert!(writes(&io).is_empty());
        assert!(!attachment.verification_due());
        assert_eq!(attachment.stop(&mut io, |_| {}), State::Unverified);
        let kept = attachment.take_saved().unwrap();
        assert_eq!(kept.epoch, EPOCH);

        // A later session, even in the old epoch's successor again, still owes the check and
        // still writes nothing.
        let mut attachment = session_after_epoch_change(&mut io, enabled, Some(kept));
        assert_eq!(attachment.state(), State::Unverified);
        assert!(writes(&io).is_empty());
        assert_eq!(attachment.take_saved().unwrap().epoch, EPOCH);
    }
}

#[test]
fn an_unreachable_device_leaves_a_stale_state_unverified() {
    let (mut io, retained) = failed_session();
    let mut attachment = Attachment::with_retained(true, retained, EPOCH + 1);
    assert_eq!(attachment.no_access(), State::Unverified);
    assert!(attachment.state().is_failure());
    assert_eq!(
        attachment.start(&mut io, DEVICE, SUBSYSTEM, |_| {}),
        State::Unverified
    );
    assert!(io.events.is_empty());
    assert_eq!(attachment.take_saved().unwrap().epoch, EPOCH);
}

#[test]
fn after_a_verified_reset_a_boost_is_saved_under_the_new_epoch() {
    let (_, retained) = failed_session();
    let mut io = Io::default();
    let mut attachment = session_after_epoch_change(&mut io, true, retained);
    assert_eq!(attachment.state(), State::Boosted);
    io.drop_write = Some((MUX, 1));
    assert_eq!(attachment.stop(&mut io, |_| {}), State::RestoreFailed);
    assert_eq!(attachment.take_saved().unwrap().epoch, EPOCH + 1);
}

#[test]
fn access_refused_during_a_restore_keeps_the_state_for_the_same_epoch() {
    // The register backend starts to refuse (suspend revocation) after the first restore
    // write: a failed restore, never a confirmed one, and the state is kept.
    let (mut io, mut attachment) = boosted_session();
    io.fail_after_write = Some(io.write_count + 1);
    assert_eq!(attachment.stop(&mut io, |_| {}), State::RestoreFailed);
    assert!(attachment.state().is_failure());
    assert_eq!(cause_words(attachment.cause())[0], 2);
    assert_eq!(attachment.take_saved().unwrap().epoch, EPOCH);
}

#[test]
fn a_session_that_may_not_boost_restores_and_never_boosts() {
    // A direct diagnostic open (or the parameter off): `enabled` is false. It still owes the
    // restore of a kept state of this epoch, and it never starts a boost.
    let (mut io, retained) = failed_session();
    let mut attachment = Attachment::with_retained(false, retained, EPOCH);
    assert!(attachment.restore_due());
    assert!(!attachment.wants_start());
    assert_eq!(attachment.stop(&mut io, |_| {}), State::Restored);
    assert!(!attachment.wants_start());
    assert_eq!(
        attachment.start(&mut io, DEVICE, SUBSYSTEM, |_| {}),
        State::Restored
    );
    assert!(!writes(&io).contains(&(PWM_DUTY, PWM_PENDING | BOOST_DUTY)));
    assert_fallback(&io);
}

// Order: an earlier session's state is resolved by `resolve` before the session brings up any
// engine; the boost attachment of the session cannot hold or act on one.

#[test]
fn resolve_restores_a_kept_state_and_never_boosts() {
    let (mut io, retained) = failed_session();
    let resolution = resolve(retained.unwrap(), EPOCH, &mut io, DEVICE, SUBSYSTEM, |_| {});
    assert_eq!(resolution.state, State::Restored);
    assert!(resolution.kept.is_none());
    assert!(!writes(&io).contains(&(PWM_DUTY, PWM_PENDING | BOOST_DUTY)));
    assert_fallback(&io);
}

#[test]
fn resolve_keeps_the_state_and_fails_when_the_restore_fails() {
    let (mut io, retained) = failed_session();
    io.drop_write = Some((MUX, 1));
    let resolution = resolve(retained.unwrap(), EPOCH, &mut io, DEVICE, SUBSYSTEM, |_| {});
    assert_eq!(resolution.state, State::RestoreFailed);
    assert!(resolution.state.is_failure());
    assert_eq!(resolution.kept.unwrap().epoch, EPOCH);
}

#[test]
fn resolve_only_reads_for_a_stale_state() {
    // Verified: dropped, nothing written.
    let (_, retained) = failed_session();
    let mut io = Io::default();
    let resolution = resolve(
        retained.unwrap(),
        EPOCH + 1,
        &mut io,
        DEVICE,
        SUBSYSTEM,
        |_| {},
    );
    assert_eq!(resolution.state, State::Invalidated);
    assert!(resolution.kept.is_none() && writes(&io).is_empty());

    // Not verified: kept under its own epoch, nothing written.
    let (mut io, retained) = failed_session();
    let resolution = resolve(
        retained.unwrap(),
        EPOCH + 1,
        &mut io,
        DEVICE,
        SUBSYSTEM,
        |_| {},
    );
    assert_eq!(resolution.state, State::Unverified);
    assert!(resolution.state.is_failure() && writes(&io).is_empty());
    assert_eq!(resolution.kept.unwrap().epoch, EPOCH);
}

#[test]
fn resolve_without_access_keeps_the_state_and_fails() {
    for (epoch, state) in [(EPOCH, State::Lost), (EPOCH + 1, State::Unverified)] {
        let (_, retained) = failed_session();
        let resolution = resolve_without_access(retained.unwrap(), epoch);
        assert_eq!(resolution.state, state);
        assert!(resolution.state.is_failure());
        assert_eq!(resolution.kept.unwrap().epoch, EPOCH);
    }
}

#[test]
fn the_boost_attachment_of_a_session_holds_no_earlier_state() {
    // `Attachment::new` takes no kept state: after `resolve`, the later boost step has
    // nothing to restore or verify, and its first register access is the boost admission.
    let mut io = Io::default();
    let mut attachment = Attachment::new(true, EPOCH);
    assert!(!attachment.restore_due() && !attachment.verification_due());
    assert_eq!(attachment.stop(&mut io, |_| {}), State::Off);
    assert_eq!(attachment.verify(&mut io, DEVICE, SUBSYSTEM), State::Off);
    assert!(io.events.is_empty());
    assert_eq!(
        attachment.start(&mut io, DEVICE, SUBSYSTEM, |_| {}),
        State::Boosted
    );
}
