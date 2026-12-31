//! Setting the AC and DC charge limits (`ChargeLimitCommand`, see `docs/can.md`, "E-GMP
//! charge limits").
//!
//! The device sends what the head unit sends when a limit is changed on its screen: a short
//! burst of CHARGE_LIMIT_REQUEST (0x4C5) with the new value, then as many frames that ask for
//! nothing. The car reports the limits in CHARGE_LIMITS (0x151), so the command is only
//! answered once the new limit shows there and stays, or when the car didn't take it.
//!
//! One change runs at a time, and one for the other limit can wait behind it. Like
//! preconditioning, it is driven by received frames, from `can_rx_task`, so nothing is sent on
//! a sleeping bus. Its frames act on the car, so they are command frames, sent with the
//! authorization of the command that asked for them.

use core::cell::RefCell;

use core_interface::{CanFrame, CanTxFrame, CommandAuthorization, Transport, standard_id};
use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_time::{Duration, Instant};

use crate::proto::charge_limit_command::ChargerType;

const BUS_ID: u8 = 0;
/// CHARGE_LIMIT_REQUEST: the head unit's request to change a limit.
pub(crate) const CHARGE_LIMIT_REQUEST_ID: u16 = 0x4C5;

/// Frames with the new value, then the same number that ask for nothing.
const FRAMES_PER_STEP: u8 = 3;
const BURST_FRAMES: u8 = FRAMES_PER_STEP * 2;
/// Between two frames of a burst.
const BURST_PERIOD: Duration = Duration::from_millis(40);
/// How long the car has to report the new limit after a burst, and hold it. In the EV6 logs it
/// shows within about 0.6 s of the first request; the rest is margin.
const CONFIRM_TIMEOUT: Duration = Duration::from_secs(5);
/// How long the new limit has to stay. CHARGE_LIMITS comes every 0.6 s, so one report alone
/// never counts as a success. No log shows a limit going back by itself: this is a precaution.
const HOLD: Duration = Duration::from_secs(1);
/// Bursts sent again after the first: in an Ioniq 5 log the car ignored two requests. The app waits 15 s for the answer.
const MAX_RETRIES: u8 = 1;
/// A change that saw no frame for this long is given up: the bus went silent.
const SILENCE_TIMEOUT: Duration = Duration::from_secs(7);

/// The limits the car's own settings offer.
const MIN_PERCENT: u32 = 50;
const MAX_PERCENT: u32 = 100;
const STEP_PERCENT: u32 = 10;

pub(crate) const BUSY: &str = "the car is still applying the last charge limit change";
/// Not "did not change": with the car off, it can take the change without reporting it.
pub(crate) const NOT_APPLIED: &str = "the car did not confirm the new charge limit";
pub(crate) const SILENT: &str = "the car stopped answering";

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Limit {
    Ac,
    Dc,
}

impl Limit {
    pub(crate) fn from_charger_type(charger: ChargerType) -> Option<Self> {
        match charger {
            ChargerType::Unspecified => None,
            ChargerType::Ac => Some(Self::Ac),
            ChargerType::Dc => Some(Self::Dc),
        }
    }
}

/// Whether the car's settings offer this limit.
pub(crate) fn is_valid_percent(percent: u32) -> bool {
    (MIN_PERCENT..=MAX_PERCENT).contains(&percent) && percent.is_multiple_of(STEP_PERCENT)
}

/// The request for a new limit: 0.5 % steps in the limit's byte, `FF` (no change) in the
/// other's and everywhere else, as an EV6's head unit sends it.
fn request_data(limit: Limit, percent: u32) -> [u8; 8] {
    let mut data = [0xFF; 8];
    let byte = match limit {
        Limit::Ac => 4,
        Limit::Dc => 5,
    };
    data[byte] = (percent * 2) as u8;
    data
}

/// Asks for nothing: ends the request.
const RELEASE_DATA: [u8; 8] = [0xFF; 8];

/// The command a change answers.
pub(crate) type Reply = (Transport, u64);
/// How a change ended, for the command that asked for it.
pub(crate) type Outcome = (Reply, Result<(), &'static str>);

pub(crate) struct Change {
    pub(crate) limit: Limit,
    pub(crate) percent: u32,
    pub(crate) reply: Reply,
    pub(crate) authorization: CommandAuthorization,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Phase {
    /// `sent` frames of the burst are out.
    Burst { sent: u8, last_at: Option<Instant> },
    /// Waiting for the car to report the limit, and hold it since `held_since`.
    Confirming {
        since: Instant,
        held_since: Option<Instant>,
    },
}

struct Running {
    change: Change,
    phase: Phase,
    retries: u8,
    /// When the change last saw a frame from the car.
    last_seen: Instant,
}

impl Running {
    fn new(change: Change, now: Instant) -> Self {
        log::info!(
            "Charge limit: setting {:?} to {} %",
            change.limit,
            change.percent
        );
        Self {
            change,
            phase: Phase::Burst {
                sent: 0,
                last_at: None,
            },
            retries: 0,
            last_seen: now,
        }
    }
}

struct Session {
    running: Option<Running>,
    /// A change to the other limit, started once the running one is done.
    waiting: Option<Change>,
}

impl Session {
    const fn new() -> Self {
        Self {
            running: None,
            waiting: None,
        }
    }

    fn request(&mut self, change: Change, now: Instant) -> Result<(), &'static str> {
        match &self.running {
            None => self.running = Some(Running::new(change, now)),
            Some(running) if running.change.limit != change.limit && self.waiting.is_none() => {
                self.waiting = Some(change);
            }
            Some(_) => return Err(BUSY),
        }
        Ok(())
    }

    /// The limits the car reports, from CHARGE_LIMITS. Returns the running change's outcome
    /// once the car has held the new limit, and starts the waiting one.
    fn on_limits(&mut self, ac: u32, dc: u32, now: Instant) -> Option<Outcome> {
        let running = self.running.as_mut()?;
        let Phase::Confirming { held_since, .. } = &mut running.phase else {
            return None;
        };
        let reported = match running.change.limit {
            Limit::Ac => ac,
            Limit::Dc => dc,
        };
        if reported != running.change.percent {
            *held_since = None;
            return None;
        }
        let since = *held_since.get_or_insert(now);
        if now < since + HOLD {
            return None;
        }
        log::info!("Charge limit: the car took it");
        let reply = running.change.reply;
        self.running = self.waiting.take().map(|c| Running::new(c, now));
        Some((reply, Ok(())))
    }

    /// Ends every change: the car isn't taking them, so the waiting one isn't tried either.
    fn fail(&mut self, why: &'static str) -> impl Iterator<Item = Outcome> + use<> {
        log::warn!("Charge limit: failed ({why})");
        let running = self.running.take().map(|r| r.change);
        [running, self.waiting.take()]
            .into_iter()
            .flatten()
            .map(move |change| (change.reply, Err(why)))
    }

    /// Whether the running change has seen no frame for too long. It is then given up, so that
    /// nothing goes out when the car wakes up later.
    fn is_silent(&self, now: Instant) -> bool {
        self.running
            .as_ref()
            .is_some_and(|r| now > r.last_seen + SILENCE_TIMEOUT)
    }

    /// Moves the change on at `now`, on a received frame: the next frame to send, if one is
    /// due, or why every change failed.
    fn poll(&mut self, now: Instant) -> Result<Option<CanTxFrame>, &'static str> {
        if self.is_silent(now) {
            return Err(SILENT);
        }
        let Some(running) = self.running.as_mut() else {
            return Ok(None);
        };
        running.last_seen = now;
        match running.phase {
            Phase::Burst { sent, last_at } => {
                if last_at.is_some_and(|at| now < at + BURST_PERIOD) {
                    return Ok(None);
                }
                let sent = sent + 1;
                running.phase = if sent < BURST_FRAMES {
                    Phase::Burst {
                        sent,
                        last_at: Some(now),
                    }
                } else {
                    Phase::Confirming {
                        since: now,
                        held_since: None,
                    }
                };
                let data = if sent <= FRAMES_PER_STEP {
                    request_data(running.change.limit, running.change.percent)
                } else {
                    RELEASE_DATA
                };
                Ok(Some(CanTxFrame::command(
                    &running.change.authorization,
                    CanFrame {
                        bus_id: BUS_ID,
                        id: standard_id(CHARGE_LIMIT_REQUEST_ID),
                        data,
                        dlc: 8,
                    },
                )))
            }
            Phase::Confirming { since, .. } if now > since + CONFIRM_TIMEOUT => {
                if running.retries >= MAX_RETRIES {
                    return Err(NOT_APPLIED);
                }
                running.retries += 1;
                log::warn!(
                    "Charge limit: sent again ({}/{MAX_RETRIES})",
                    running.retries
                );
                running.phase = Phase::Burst {
                    sent: 0,
                    last_at: None,
                };
                Ok(None)
            }
            Phase::Confirming { .. } => Ok(None),
        }
    }
}

static SESSION: Mutex<CriticalSectionRawMutex, RefCell<Session>> =
    Mutex::new(RefCell::new(Session::new()));

/// The outcomes to answer, read by `handle_basic_commands_task`. At most one running and one
/// waiting change can end at once.
pub(crate) static OUTCOMES: Channel<CriticalSectionRawMutex, Outcome, 4> = Channel::new();

/// Never blocks the RX path. A lost outcome only costs the app a timeout.
fn report(outcomes: impl IntoIterator<Item = Outcome>) {
    for outcome in outcomes {
        let _ = OUTCOMES.try_send(outcome);
    }
}

/// Starts a change, or queues it behind the other limit's. Its requirements were checked
/// before. The outcome comes on [`OUTCOMES`].
pub(crate) fn request(change: Change) -> Result<(), &'static str> {
    SESSION.lock(|s| s.borrow_mut().request(change, Instant::now()))
}

/// Whether a change is being made. The limits the car reports are then about to change.
pub(crate) fn is_running() -> bool {
    SESSION.lock(|s| s.borrow().running.is_some())
}

/// The limits the car reports.
pub(crate) fn on_limits(ac: u32, dc: u32) {
    report(SESSION.lock(|s| s.borrow_mut().on_limits(ac, dc, Instant::now())));
}

/// Runs the change on a received frame: sends the next frame of the burst when it is due.
pub(crate) fn track_charge_limits() {
    let polled = SESSION.lock(|s| {
        let mut s = s.borrow_mut();
        s.poll(Instant::now()).map_err(|why| s.fail(why))
    });
    match polled {
        // Never block the RX path: a full channel loses the frame, and the burst is sent again
        // if the car doesn't take it.
        Ok(Some(frame)) => {
            if let Some(channel) = core_interface::can_tx_channel(BUS_ID) {
                let _ = channel.try_send(frame);
            }
        }
        Ok(None) => {}
        Err(outcomes) => report(outcomes),
    }
}

/// Gives up a change whose car went silent, so its command is still answered. Called about
/// once a second, since no frame arrives to do it.
pub(crate) fn give_up_if_silent() {
    let outcomes = SESSION.lock(|s| {
        let mut s = s.borrow_mut();
        s.is_silent(Instant::now()).then(|| s.fail(SILENT))
    });
    report(outcomes.into_iter().flatten());
}

#[cfg(test)]
pub(crate) fn reset_charge_limits_for_tests() {
    SESSION.lock(|s| *s.borrow_mut() = Session::new());
    while OUTCOMES.try_receive().is_ok() {}
}

#[cfg(test)]
mod tests {
    use super::*;
    use alloc::vec::Vec;

    const PHONE: &[u8] = b"ble:\x01\x02\x03\x04\x05\x06";
    const FF: u8 = 0xFF;

    fn change(limit: Limit, percent: u32, message_id: u64) -> Change {
        Change {
            limit,
            percent,
            reply: (Transport::Ble, message_id),
            authorization: CommandAuthorization::for_tests(PHONE),
        }
    }

    fn at(ms: u64) -> Instant {
        Instant::from_millis(100_000 + ms)
    }

    /// Polls every 10 ms over `ms`, with the car reporting `limits` every 200 ms. Returns the
    /// frames sent with their time, and the outcomes with theirs.
    #[allow(clippy::type_complexity)]
    fn run(
        s: &mut Session,
        ms: core::ops::Range<u64>,
        limits: (u32, u32),
    ) -> (Vec<(u64, [u8; 8])>, Vec<(u64, Outcome)>) {
        let (mut frames, mut outcomes) = (Vec::new(), Vec::new());
        for t in ms.step_by(10) {
            match s.poll(at(t)) {
                Ok(Some(frame)) => {
                    assert!(frame.is_command(), "it acts on the car");
                    assert_eq!(frame.frame().id, standard_id(CHARGE_LIMIT_REQUEST_ID));
                    frames.push((t, frame.frame().data));
                }
                Ok(None) => {}
                Err(why) => outcomes.extend(s.fail(why).map(|o| (t, o))),
            }
            if t.is_multiple_of(200) {
                outcomes.extend(s.on_limits(limits.0, limits.1, at(t)).map(|o| (t, o)));
            }
        }
        (frames, outcomes)
    }

    #[test]
    fn only_the_cars_own_steps_are_valid() {
        let valid: Vec<u32> = (0..=300).filter(|p| is_valid_percent(*p)).collect();
        assert_eq!(valid, [50, 60, 70, 80, 90, 100]);
    }

    #[test]
    fn a_change_is_three_requests_then_three_releases_40_ms_apart() {
        let mut s = Session::new();
        s.request(change(Limit::Ac, 80, 1), at(0)).unwrap();
        let (frames, _) = run(&mut s, 0..1_000, (90, 100));
        let set = [FF, FF, FF, FF, 0xA0, FF, FF, FF];
        let release = [FF; 8];
        assert_eq!(
            frames,
            [
                (0, set),
                (40, set),
                (80, set),
                (120, release),
                (160, release),
                (200, release)
            ]
        );
    }

    /// Requests from log_30, limits changed on the EV6's screen.
    #[test]
    fn a_request_is_the_ev6_head_units_own() {
        assert_eq!(
            request_data(Limit::Ac, 80),
            [0xFF, 0xFF, 0xFF, 0xFF, 0xA0, 0xFF, 0xFF, 0xFF]
        );
        assert_eq!(
            request_data(Limit::Dc, 90),
            [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xB4, 0xFF, 0xFF]
        );
    }

    #[test]
    fn each_limit_has_its_own_byte_and_leaves_the_other() {
        assert_eq!(
            request_data(Limit::Dc, 100),
            [FF, FF, FF, FF, FF, 0xC8, FF, FF]
        );
        assert_eq!(
            request_data(Limit::Ac, 50),
            [FF, FF, FF, FF, 0x64, FF, FF, FF]
        );
    }

    #[test]
    fn it_succeeds_once_the_car_holds_the_new_limit() {
        let mut s = Session::new();
        s.request(change(Limit::Dc, 80, 7), at(0)).unwrap();
        let (_, before) = run(&mut s, 0..3_000, (80, 100));
        assert!(before.is_empty(), "the AC limit doesn't count");
        let (frames, after) = run(&mut s, 3_000..5_000, (80, 80));
        assert!(frames.is_empty(), "not sent again");
        assert_eq!(after, [(4_000, ((Transport::Ble, 7), Ok(())))]);
        assert!(s.running.is_none());
    }

    #[test]
    fn a_limit_that_goes_back_is_not_a_success() {
        let mut s = Session::new();
        s.request(change(Limit::Ac, 80, 1), at(0)).unwrap();
        let (_, outcomes) = run(&mut s, 0..800, (80, 100));
        assert!(outcomes.is_empty(), "held for less than a second");
        let (_, outcomes) = run(&mut s, 800..1_200, (90, 100));
        assert!(outcomes.is_empty());
        let (_, outcomes) = run(&mut s, 1_200..2_000, (80, 100));
        assert!(outcomes.is_empty(), "the second starts again");
    }

    #[test]
    fn a_change_the_car_ignores_is_sent_again_then_fails_before_the_app_gives_up() {
        let mut s = Session::new();
        s.request(change(Limit::Ac, 80, 1), at(0)).unwrap();
        s.request(change(Limit::Dc, 90, 2), at(0)).unwrap();
        let (frames, outcomes) = run(&mut s, 0..30_000, (100, 100));
        assert_eq!(frames.len(), 2 * BURST_FRAMES as usize);
        let answered: Vec<Outcome> = outcomes.iter().map(|&(_, o)| o).collect();
        assert_eq!(
            answered,
            [
                ((Transport::Ble, 1), Err(NOT_APPLIED)),
                ((Transport::Ble, 2), Err(NOT_APPLIED))
            ]
        );
        assert!(outcomes.iter().all(|&(t, _)| t < 12_000));
    }

    #[test]
    fn the_other_limit_waits_and_the_same_one_is_refused() {
        let mut s = Session::new();
        s.request(change(Limit::Ac, 80, 1), at(0)).unwrap();
        assert_eq!(s.request(change(Limit::Ac, 90, 2), at(0)), Err(BUSY));
        s.request(change(Limit::Dc, 70, 3), at(0)).unwrap();
        assert_eq!(s.request(change(Limit::Dc, 60, 4), at(0)), Err(BUSY));

        // Up to the AC limit's confirmation: the DC one starts right after it.
        let (frames, first) = run(&mut s, 0..1_210, (80, 100));
        assert_eq!(frames.len(), usize::from(BURST_FRAMES));
        assert_eq!(frames[0].1, request_data(Limit::Ac, 80));
        assert_eq!(first, [(1_200, ((Transport::Ble, 1), Ok(())))]);
        let (frames, second) = run(&mut s, 1_210..3_500, (80, 70));
        assert_eq!(frames.len(), usize::from(BURST_FRAMES));
        assert_eq!(frames[0].1, request_data(Limit::Dc, 70));
        assert_eq!(second.len(), 1);
        assert_eq!(second[0].1, ((Transport::Ble, 3), Ok(())));
    }

    #[test]
    fn nothing_goes_out_when_the_car_comes_back_after_a_silence() {
        let mut s = Session::new();
        s.request(change(Limit::Ac, 80, 1), at(0)).unwrap();
        assert!(s.poll(at(0)).unwrap().is_some());
        assert!(!s.is_silent(at(6_000)));
        assert!(s.is_silent(at(7_001)));
        assert_eq!(s.poll(at(60_000)).err(), Some(SILENT));
    }
}
