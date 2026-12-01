//! Scans the tinySA at a fixed rate on its own thread, so 50 Hz sampling does not hold up
//! the worker loop that also drives the VTX.

use super::device::Device;
use crate::power_meter::reading_rate::ReadingRate;
use anyhow::Result;
use std::collections::VecDeque;
use std::io;
use std::sync::mpsc::{self, Receiver, RecvTimeoutError, Sender, TryRecvError};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

pub(super) const SCAN_INTERVAL: Duration = Duration::from_millis(20);
const REQUEST_TIMEOUT: Duration = Duration::from_secs(3);

/// Each redraw stops scanning for ~200 ms, so redrawing more often costs readings.
const SCREEN_REDRAW_INTERVAL: Duration = Duration::from_secs(2);

#[derive(Debug, Clone, Copy)]
pub(super) enum Request {
    Tune { center_mhz: u32 },
    SetExternalAttenuation { external_attenuation_db: f32 },
}

struct PendingRequest {
    request: Request,
    reply: Sender<Result<()>>,
}

/// A failure of the link itself, kept so it can be reported as an `io::Error` of the same
/// kind, which callers use to decide whether to reconnect.
#[derive(Debug, Clone)]
struct LinkFailure {
    kind: io::ErrorKind,
    message: String,
}

impl LinkFailure {
    fn from_error(error: &anyhow::Error) -> Option<Self> {
        let io_error = error.downcast_ref::<io::Error>()?;
        let is_link_failure = io_error.kind() != io::ErrorKind::TimedOut;
        is_link_failure.then(|| Self {
            kind: io_error.kind(),
            message: io_error.to_string(),
        })
    }

    fn to_error(&self) -> anyhow::Error {
        io::Error::new(self.kind, self.message.clone()).into()
    }
}

struct Sample {
    taken_at: Instant,
    dbm: f32,
}

#[derive(Default)]
struct SamplerState {
    samples: VecDeque<Sample>,
    reading_rate: ReadingRate,
    is_screen_redraw_suppressed: bool,
    last_contact: Option<Instant>,
    link_failure: Option<LinkFailure>,
}

pub(super) struct Sampler {
    state: Arc<Mutex<SamplerState>>,
    requests: Option<Sender<PendingRequest>>,
    thread: Option<JoinHandle<()>>,
}

impl Sampler {
    pub(super) fn start(device: Device) -> Result<Self> {
        let state = Arc::new(Mutex::new(SamplerState::default()));
        let (requests, request_receiver) = mpsc::channel();
        let thread_state = Arc::clone(&state);
        let thread = thread::Builder::new()
            .name("tinysa-sampler".to_string())
            .spawn(move || run(device, &thread_state, &request_receiver))?;
        Ok(Self {
            state,
            requests: Some(requests),
            thread: Some(thread),
        })
    }

    /// Samples no older than `window`, or the link failure that stopped sampling.
    pub(super) fn recent_samples_dbm(&self, window: Duration) -> Result<Vec<f32>> {
        let state = lock(&self.state);
        if let Some(failure) = &state.link_failure {
            return Err(failure.to_error());
        }
        let now = Instant::now();
        Ok(state
            .samples
            .iter()
            .filter(|sample| now.duration_since(sample.taken_at) <= window)
            .map(|sample| sample.dbm)
            .collect())
    }

    pub(super) fn last_contact(&self) -> Result<Option<Instant>> {
        let state = lock(&self.state);
        match &state.link_failure {
            Some(failure) => Err(failure.to_error()),
            None => Ok(state.last_contact),
        }
    }

    /// Unlike the samples, this is not reset by a retune, so it shows what a retune costs.
    pub(super) fn readings_per_second(&self) -> Option<f64> {
        lock(&self.state).reading_rate.per_second(Instant::now())
    }

    pub(super) fn suppress_screen_redraws(&self, is_suppressed: bool) {
        lock(&self.state).is_screen_redraw_suppressed = is_suppressed;
    }

    /// Waits for the sampler thread to carry out the request between two scans.
    pub(super) fn request(&self, request: Request) -> Result<()> {
        let (reply, reply_receiver) = mpsc::channel();
        let sent = self
            .requests
            .as_ref()
            .is_some_and(|requests| requests.send(PendingRequest { request, reply }).is_ok());
        if !sent {
            return Err(self.stopped_error(request));
        }
        match reply_receiver.recv_timeout(REQUEST_TIMEOUT) {
            Ok(result) => result,
            Err(RecvTimeoutError::Timeout) => {
                let message = format!("tinySA request timed out. request: '{request:?}'");
                Err(io::Error::new(io::ErrorKind::TimedOut, message).into())
            }
            Err(RecvTimeoutError::Disconnected) => Err(self.stopped_error(request)),
        }
    }

    fn stopped_error(&self, request: Request) -> anyhow::Error {
        match &lock(&self.state).link_failure {
            Some(failure) => failure.to_error(),
            None => {
                let message = format!("tinySA sampler has stopped. request: '{request:?}'");
                io::Error::new(io::ErrorKind::BrokenPipe, message).into()
            }
        }
    }
}

impl Drop for Sampler {
    fn drop(&mut self) {
        // Closing the request channel is what tells the sampler thread to stop.
        self.requests = None;
        if let Some(thread) = self.thread.take() {
            if thread.join().is_err() {
                log::error!(target: "meter", "tinySA sampler thread panicked.");
            }
        }
    }
}

fn lock(state: &Mutex<SamplerState>) -> MutexGuard<'_, SamplerState> {
    state.lock().unwrap_or_else(PoisonError::into_inner)
}

fn run(mut device: Device, state: &Mutex<SamplerState>, requests: &Receiver<PendingRequest>) {
    let mut next_scan = Instant::now();
    let mut next_screen_redraw = Instant::now();
    let mut is_failing = false;
    loop {
        match requests.try_recv() {
            Ok(pending) => {
                let result = carry_out(&mut device, state, pending.request);
                let is_stopping = record_outcome(state, &result).is_some();
                if pending.reply.send(result).is_err() {
                    log::debug!(target: "meter", "tinySA request finished after its requester stopped waiting. request: '{:?}'", pending.request);
                }
                if is_stopping {
                    break;
                }
                next_screen_redraw = Instant::now();
                continue;
            }
            Err(TryRecvError::Disconnected) => break,
            Err(TryRecvError::Empty) => {}
        }
        if scan_once(&mut device, state, &mut is_failing).is_some() {
            break;
        }
        let is_screen_redraw_due =
            Instant::now() >= next_screen_redraw && !lock(state).is_screen_redraw_suppressed;
        if is_screen_redraw_due {
            next_screen_redraw = Instant::now() + SCREEN_REDRAW_INTERVAL;
            if redraw_screen(&mut device, state).is_some() {
                break;
            }
        }
        next_scan = wait_for_next_scan(next_scan);
    }
    if let Err(e) = device.resume() {
        log::warn!(target: "meter", "Failed to resume tinySA sweep. error: '{e}'");
    }
}

/// Samples taken before a retune or an attenuation change describe a different
/// measurement, so they are discarded once it succeeds.
fn carry_out(device: &mut Device, state: &Mutex<SamplerState>, request: Request) -> Result<()> {
    match request {
        Request::Tune { center_mhz } => device.tune(center_mhz)?,
        Request::SetExternalAttenuation {
            external_attenuation_db,
        } => device.set_external_attenuation_db(external_attenuation_db)?,
    }
    lock(state).samples.clear();
    Ok(())
}

/// Returns the link failure that should stop the sampler, if any.
fn redraw_screen(device: &mut Device, state: &Mutex<SamplerState>) -> Option<LinkFailure> {
    let result = device.redraw_screen();
    if let Err(e) = &result {
        log::warn!(target: "meter", "tinySA screen redraw failed. error: '{e}'");
    }
    record_outcome(state, &result)
}

/// Returns the link failure that should stop the sampler, if any.
fn scan_once(
    device: &mut Device,
    state: &Mutex<SamplerState>,
    is_failing: &mut bool,
) -> Option<LinkFailure> {
    let result = device.read_peak_dbm();
    match &result {
        Ok(dbm) => {
            if *is_failing {
                log::info!(target: "meter", "tinySA readings recovered.");
            }
            let taken_at = Instant::now();
            let mut state = lock(state);
            state.reading_rate.record(taken_at);
            state.samples.push_back(Sample {
                taken_at,
                dbm: *dbm,
            });
            discard_old_samples(&mut state.samples, taken_at);
        }
        Err(e) if !*is_failing => {
            log::warn!(target: "meter", "tinySA reading failed, retrying. error: '{e}'")
        }
        Err(_) => {}
    }
    *is_failing = result.is_err();
    record_outcome(state, &result)
}

fn record_outcome<T>(state: &Mutex<SamplerState>, result: &Result<T>) -> Option<LinkFailure> {
    let mut state = lock(state);
    match result {
        Ok(_) => {
            state.last_contact = Some(Instant::now());
            None
        }
        Err(e) => {
            let failure = LinkFailure::from_error(e)?;
            log::error!(target: "meter", "tinySA link failed, sampling stopped. error: '{}'", failure.message);
            state.link_failure = Some(failure.clone());
            Some(failure)
        }
    }
}

const SAMPLE_RETENTION: Duration = Duration::from_secs(2);

fn discard_old_samples(samples: &mut VecDeque<Sample>, now: Instant) {
    while samples
        .front()
        .is_some_and(|sample| now.duration_since(sample.taken_at) > SAMPLE_RETENTION)
    {
        samples.pop_front();
    }
}

/// Keeps a steady rate; after a slow scan or a request it starts again from now instead
/// of catching up with a burst of scans.
fn wait_for_next_scan(previous: Instant) -> Instant {
    let now = Instant::now();
    let next = previous + SCAN_INTERVAL;
    if next <= now {
        return now;
    }
    thread::sleep(next - now);
    next
}
