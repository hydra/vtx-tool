use crate::conn_status::PortState;
use std::time::{Duration, Instant};

const RESPONSE_WINDOW: Duration = Duration::from_millis(500);
const REOPEN_INTERVAL: Duration = Duration::from_secs(1);
const NO_RESPONSE_TIMEOUT: Duration = Duration::from_secs(3);

/// One device the user has asked to be connected to, independent of whether its port is
/// currently open: the link can drop and be reopened while the user's intent stays the same,
/// and only an explicit disconnect clears that intent.
pub struct DeviceConnection<L> {
    wanted_port: Option<String>,
    pub link: Option<L>,
    last_seen: Option<Instant>,
    awaiting_first_reply_since: Option<Instant>,
    last_reopen_attempt: Instant,
}

impl<L> DeviceConnection<L> {
    pub fn new() -> Self {
        Self {
            wanted_port: None,
            link: None,
            last_seen: None,
            awaiting_first_reply_since: None,
            last_reopen_attempt: Instant::now(),
        }
    }

    pub fn is_wanted(&self) -> bool {
        self.wanted_port.is_some()
    }

    pub fn attach(&mut self, port: String, link: L) {
        self.wanted_port = Some(port);
        self.link = Some(link);
        self.last_seen = None;
        self.awaiting_first_reply_since = Some(Instant::now());
    }

    pub fn reattach(&mut self, link: L) {
        self.link = Some(link);
        self.last_seen = None;
    }

    pub fn release(&mut self) -> Option<L> {
        self.wanted_port = None;
        self.last_seen = None;
        self.awaiting_first_reply_since = None;
        self.link.take()
    }

    pub fn drop_link(&mut self) {
        self.link = None;
        self.last_seen = None;
    }

    pub fn mark_seen(&mut self) {
        self.last_seen = Some(Instant::now());
        self.awaiting_first_reply_since = None;
    }

    pub fn is_responding(&self) -> bool {
        self.last_seen
            .is_some_and(|seen| seen.elapsed() < RESPONSE_WINDOW)
    }

    /// The port to reopen, when the user still wants this device but its link has dropped and
    /// the previous attempt was long enough ago.
    pub fn port_due_for_reopen(&mut self) -> Option<String> {
        if self.link.is_some() || self.last_reopen_attempt.elapsed() < REOPEN_INTERVAL {
            return None;
        }
        let port = self.wanted_port.clone()?;
        self.last_reopen_attempt = Instant::now();
        Some(port)
    }

    pub fn port_state(&self, previous: PortState) -> PortState {
        let was_communicating = matches!(previous, PortState::Ready | PortState::LostCommunication);
        let silent_since_connecting = self
            .awaiting_first_reply_since
            .is_some_and(|since| since.elapsed() >= NO_RESPONSE_TIMEOUT);
        if !self.is_wanted() {
            PortState::Disconnected
        } else if self.link.is_some() && self.is_responding() {
            PortState::Ready
        } else if was_communicating {
            PortState::LostCommunication
        } else if silent_since_connecting {
            PortState::NotResponding
        } else {
            PortState::Connecting
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn freshly_attached_link_is_connecting_until_it_replies() {
        let mut connection = DeviceConnection::new();
        connection.attach("COM1".to_string(), ());
        assert_eq!(
            connection.port_state(PortState::Disconnected),
            PortState::Connecting
        );
        connection.mark_seen();
        assert_eq!(
            connection.port_state(PortState::Connecting),
            PortState::Ready
        );
    }

    #[test]
    fn a_dropped_link_that_had_replied_is_lost_not_disconnected() {
        let mut connection = DeviceConnection::new();
        connection.attach("COM1".to_string(), ());
        connection.mark_seen();
        connection.drop_link();
        assert_eq!(
            connection.port_state(PortState::Ready),
            PortState::LostCommunication
        );
    }

    #[test]
    fn release_stops_reopening_a_dropped_link() {
        let mut connection = DeviceConnection::<()>::new();
        connection.attach("COM1".to_string(), ());
        connection.drop_link();
        connection.release();
        connection.last_reopen_attempt = Instant::now() - REOPEN_INTERVAL;
        assert_eq!(connection.port_due_for_reopen(), None);
        assert_eq!(
            connection.port_state(PortState::LostCommunication),
            PortState::Disconnected
        );
    }

    #[test]
    fn a_wanted_dropped_link_is_reopened() {
        let mut connection = DeviceConnection::<()>::new();
        connection.attach("COM1".to_string(), ());
        connection.drop_link();
        connection.last_reopen_attempt = Instant::now() - REOPEN_INTERVAL;
        assert_eq!(connection.port_due_for_reopen().as_deref(), Some("COM1"));
    }
}
