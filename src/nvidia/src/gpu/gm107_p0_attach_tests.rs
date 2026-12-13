// Session attachment (`gm107_p0_attach`), on the register mock of the transition tests.

use super::*;
use crate::gpu::gm107_p0_attach::{
    cause_words, verify_unconfirmed, Attachment, State, THERMAL_HOLD_ENTER_C, THERMAL_HOLD_EXIT_C,
};
use crate::gpu::thermal_power::NvTemp;

const DEVICE: u16 = 0x1380;
const SUBSYSTEM: u32 = 0x3751_3842;
fn started(io: &mut Io) -> Attachment {
    let mut attachment = Attachment::new(true);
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
    let mut attachment = Attachment::new(false);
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
        let mut attachment = Attachment::new(true);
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
    assert!(!attachment.ends_unconfirmed());
}

/// A boosted session whose restore failed at `MUX`: the device as that session left it, with
/// the write fault removed. The session ends unconfirmed and its saved state is dropped.
fn failed_session() -> Io {
    let (mut io, mut attachment) = boosted_session();
    io.drop_write = Some((MUX, 1));
    assert_eq!(attachment.stop(&mut io, |_| {}), State::RestoreFailed);
    assert!(attachment.ends_unconfirmed());
    io.drop_write = None;
    io.events.clear();
    io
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
    assert!(attachment.ends_unconfirmed());
}

#[test]
fn a_lost_device_gets_no_register_access() {
    let (mut io, mut attachment) = boosted_session();
    assert_eq!(attachment.no_access(), State::Lost);
    assert!(attachment.state().is_failure());
    assert!(!attachment.restore_due());
    assert_eq!(attachment.stop(&mut io, |_| {}), State::Lost);
    assert!(io.events.is_empty());
    assert!(attachment.ends_unconfirmed());

    // Before the boost: nothing is started later either.
    let mut attachment = Attachment::new(true);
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

// A session that ends without a confirmed restore leaves only a fact for the device. The next
// bring-up owes the read-only check; no later session writes the old entry state.

#[test]
fn a_confirmed_restore_ends_the_session_confirmed() {
    let (mut io, mut attachment) = boosted_session();
    assert!(attachment.ends_unconfirmed());
    assert_eq!(attachment.stop(&mut io, |_| {}), State::Restored);
    assert!(!attachment.ends_unconfirmed());
}

#[test]
fn access_refused_during_a_restore_ends_the_session_unconfirmed() {
    // The register backend starts to refuse (suspend revocation) after the first restore
    // write: a failed restore, never a confirmed one.
    let (mut io, mut attachment) = boosted_session();
    io.fail_after_write = Some(io.write_count + 1);
    assert_eq!(attachment.stop(&mut io, |_| {}), State::RestoreFailed);
    assert!(attachment.state().is_failure());
    assert_eq!(cause_words(attachment.cause())[0], 2);
    assert!(attachment.ends_unconfirmed());
}

#[test]
fn the_check_after_an_unconfirmed_session_only_reads() {
    // The device still as the failed restore left it: not verified, nothing written.
    let mut io = failed_session();
    let (state, cause) = verify_unconfirmed(&mut io, DEVICE, SUBSYSTEM);
    assert_eq!(state, State::Unverified);
    assert!(state.is_failure());
    assert_eq!(cause_words(cause)[0], 3);
    assert!(writes(&io).is_empty());

    // The same check again in a later bring-up: still not verified, still nothing written.
    let (state, _) = verify_unconfirmed(&mut io, DEVICE, SUBSYSTEM);
    assert_eq!(state, State::Unverified);
    assert!(writes(&io).is_empty());

    // A device that presents the admitted entry state (for example after a reset): verified
    // by read-back, nothing written, and not reported as restored.
    let mut io = Io::default();
    let (state, cause) = verify_unconfirmed(&mut io, DEVICE, SUBSYSTEM);
    assert_eq!(state, State::Verified);
    assert!(!state.is_failure() && cause.is_none());
    assert_ne!(state, State::Restored);
    assert!(writes(&io).is_empty());
}

#[test]
fn the_check_fails_closed_on_a_register_error() {
    let mut io = Io {
        fail_read: Some(1),
        ..Io::default()
    };
    let (state, cause) = verify_unconfirmed(&mut io, DEVICE, SUBSYSTEM);
    assert_eq!(state, State::Unverified);
    assert_eq!(cause_words(cause)[0], 2);
    assert!(writes(&io).is_empty());
}

#[test]
fn no_later_session_writes_an_earlier_entry_state() {
    // The boost attachment of a new session starts empty: it has no restore to run, so the
    // entry state of the failed session cannot be written again. On the unrestored device its
    // boost is refused by the library's admission, without a write.
    let mut io = failed_session();
    for enabled in [false, true] {
        let mut attachment = Attachment::new(enabled);
        assert!(!attachment.restore_due() && !attachment.ends_unconfirmed());
        assert_eq!(attachment.stop(&mut io, |_| {}), State::Off);
        let state = attachment.start(&mut io, DEVICE, SUBSYSTEM, |_| {});
        assert_eq!(state, if enabled { State::Refused } else { State::Off });
        assert!(writes(&io).is_empty());
    }
}

#[test]
fn after_a_verified_check_a_session_boosts_and_restores_as_usual() {
    let mut io = Io::default();
    assert_eq!(
        verify_unconfirmed(&mut io, DEVICE, SUBSYSTEM).0,
        State::Verified
    );
    let mut attachment = started(&mut io);
    assert_eq!(attachment.state(), State::Boosted);
    assert_eq!(attachment.stop(&mut io, |_| {}), State::Restored);
    assert_fallback(&io);
    assert!(!attachment.ends_unconfirmed());
}

fn tick(io: &mut Io, attachment: &mut Attachment, celsius: Option<i32>) -> bool {
    attachment.thermal_tick(
        io,
        celsius.map(NvTemp::from_celsius),
        DEVICE,
        SUBSYSTEM,
        |_| {},
    )
}

#[test]
fn the_thermal_hold_restores_when_hot_and_boosts_again_when_cool() {
    let (clean, _) = clean_restore();
    let clean: Vec<_> = clean.into_iter().map(|(_, write)| write).collect();
    let (mut io, mut attachment) = boosted_session();
    // Below the hold: nothing.
    assert!(!tick(
        &mut io,
        &mut attachment,
        Some(THERMAL_HOLD_ENTER_C - 1)
    ));
    assert!(io.events.is_empty());
    // Hot: the session's own restore, exactly as at the end of a session.
    assert!(tick(&mut io, &mut attachment, Some(THERMAL_HOLD_ENTER_C)));
    assert_eq!(attachment.state(), State::Restored);
    assert!(attachment.held());
    assert_eq!(writes(&io), clean);
    assert_fallback(&io);
    io.events.clear();
    // Between the two thresholds, hot again, or no reading: held, nothing written.
    for celsius in [
        Some(THERMAL_HOLD_EXIT_C + 1),
        Some(THERMAL_HOLD_ENTER_C + 4),
        None,
    ] {
        assert!(!tick(&mut io, &mut attachment, celsius));
    }
    assert!(io.events.is_empty());
    // Cool: boosted again, with the entry state saved for the next restore.
    assert!(tick(&mut io, &mut attachment, Some(THERMAL_HOLD_EXIT_C)));
    assert_eq!(attachment.state(), State::Boosted);
    assert!(!attachment.held());
    assert!(attachment.restore_due());
    assert_eq!(io.regs[&PWM_DUTY], BOOST_DUTY);
    // A boosted session below the hold is left alone; the end of the session restores.
    io.events.clear();
    assert!(!tick(&mut io, &mut attachment, Some(THERMAL_HOLD_EXIT_C)));
    assert!(io.events.is_empty());
    assert_eq!(attachment.stop(&mut io, |_| {}), State::Restored);
    assert_fallback(&io);
}

#[test]
fn a_failed_thermal_restore_ends_the_hold_like_a_failed_session_restore() {
    let (mut io, mut attachment) = boosted_session();
    io.drop_write = Some((MUX, 1));
    assert!(tick(&mut io, &mut attachment, Some(THERMAL_HOLD_ENTER_C)));
    assert_eq!(attachment.state(), State::RestoreFailed);
    assert!(attachment.state().is_failure());
    assert!(!attachment.held());
    assert!(attachment.ends_unconfirmed());
    io.drop_write = None;
    io.events.clear();
    // Neither a cool reading nor the end of the session writes again.
    assert!(!tick(&mut io, &mut attachment, Some(20)));
    assert_eq!(attachment.stop(&mut io, |_| {}), State::RestoreFailed);
    assert!(io.events.is_empty());
}

#[test]
fn sessions_that_never_boosted_ignore_the_temperature() {
    let mut io = Io::default();
    for mut attachment in [Attachment::new(false), {
        let mut refused = Attachment::new(true);
        refused.start(&mut io, 0x1380, 0x3751_1043, |_| {});
        refused
    }] {
        for celsius in [Some(120), Some(20)] {
            assert!(!tick(&mut io, &mut attachment, celsius));
        }
    }
    assert!(io.events.is_empty());
}

#[test]
fn a_boosted_session_without_a_reading_is_treated_as_hot() {
    let (mut io, mut attachment) = boosted_session();
    assert!(tick(&mut io, &mut attachment, None));
    assert_eq!(attachment.state(), State::Restored);
    assert!(attachment.held());
    assert_fallback(&io);
}
