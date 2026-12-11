// Session attachment (`gm107_p0_attach`), on the register mock of the transition tests.

use super::*;
use crate::gpu::gm107_p0_attach::{cause_words, Attachment, State};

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
    assert!(!attachment.holds_saved());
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
        assert!(!attachment.holds_saved());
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
    assert!(attachment.holds_saved());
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
    assert!(!attachment.holds_saved());
    assert_eq!(attachment.stop(&mut io, |_| {}), State::RestoreFailed);
    assert_eq!(attachment.no_access(), State::RestoreFailed);
    assert!(io.events.is_empty());
}

#[test]
fn a_lost_device_gets_no_register_access() {
    let (mut io, mut attachment) = boosted_session();
    assert_eq!(attachment.no_access(), State::Lost);
    assert!(attachment.state().is_failure());
    assert!(!attachment.holds_saved());
    assert_eq!(attachment.stop(&mut io, |_| {}), State::Lost);
    assert!(io.events.is_empty());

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
    assert!(attachment.holds_saved());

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
