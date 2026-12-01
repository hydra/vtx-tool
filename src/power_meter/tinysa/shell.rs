//! Framing for the tinySA USB shell: commands end with `\r`, the device echoes the command
//! line and every reply ends with the `ch> ` prompt. See `assets/tinysa/README.md`.

use super::TinySaError;
use anyhow::Result;
use serialport::{ClearBuffer, SerialPort};
use std::io::{self, ErrorKind, Read, Write};
use std::time::{Duration, Instant};

const PROMPT: &str = "ch> ";
const PORT_READ_POLL: Duration = Duration::from_millis(5);
const SYNCHRONIZE_TIMEOUT: Duration = Duration::from_secs(2);

/// Longer than a scan that waits for a screen redraw (~150 ms), so the reply to a command
/// that timed out has arrived before the shell is considered idle.
const QUIET_PERIOD: Duration = Duration::from_millis(200);

/// The firmware's line buffer is 48 bytes including the terminator; longer lines are
/// silently truncated, so a different command would be executed.
const MAX_COMMAND_LENGTH: usize = 47;

const ERROR_REPLIES: &[&str] = &[
    "usage:",
    "exceeds range",
    "invalid",
    "too many arguments",
    "Command timeout",
    "keypad active",
    "usb disk mode active",
    "firmware update active",
];

pub(super) struct Shell {
    port: Box<dyn SerialPort>,
}

impl Shell {
    pub(super) fn open(path: &str) -> Result<Self> {
        // The baud rate is irrelevant over USB CDC but the serialport API requires one.
        let port = serialport::new(path, 115_200)
            .timeout(PORT_READ_POLL)
            .open()?;
        let mut shell = Self { port };
        shell.synchronize()?;
        Ok(shell)
    }

    /// Discards the power-on banner, any partly typed line and the late reply of a command
    /// that timed out, so the next reply starts clean.
    fn synchronize(&mut self) -> Result<()> {
        self.discard_until_quiet()?;
        self.send("")?;
        self.read_until_prompt(SYNCHRONIZE_TIMEOUT)?;
        self.discard_until_quiet()
    }

    pub(super) fn execute(&mut self, command: &str, timeout: Duration) -> Result<String> {
        let reply = self.query(command, timeout)?;
        let is_rejected = ERROR_REPLIES.iter().any(|error| reply.contains(error))
            || is_unknown_command(command, &reply);
        if is_rejected {
            return Err(TinySaError::CommandRejected {
                command: command.to_string(),
                reply,
            }
            .into());
        }
        Ok(reply)
    }

    /// Returns the reply without the echoed command line and the prompt. Unlike `execute`,
    /// replies are not checked for errors, because queries such as `ext_gain` report their
    /// value after a `usage:` line.
    ///
    /// A reply whose echo is not `command` belongs to another command, so the shell is
    /// resynchronized and the command sent once more. Every command this driver sends is
    /// idempotent, so sending it twice is harmless.
    pub(super) fn query(&mut self, command: &str, timeout: Duration) -> Result<String> {
        if command.len() > MAX_COMMAND_LENGTH {
            return Err(TinySaError::CommandTooLong {
                command: command.to_string(),
                max_length: MAX_COMMAND_LENGTH,
            }
            .into());
        }
        let received = self.exchange(command, timeout)?;
        if let Some(reply) = reply_to(command, &received) {
            return Ok(reply.to_string());
        }
        log::warn!(target: "meter", "tinySA reply did not echo the command, resynchronizing. command: '{command}', received: '{}'", received.escape_debug());
        self.synchronize()?;
        let received = self.exchange(command, timeout)?;
        match reply_to(command, &received) {
            Some(reply) => Ok(reply.to_string()),
            None => Err(TinySaError::ReplyOutOfSync {
                command: command.to_string(),
                received,
            }
            .into()),
        }
    }

    pub(super) fn send(&mut self, command: &str) -> io::Result<()> {
        self.port
            .clear(ClearBuffer::Input)
            .map_err(io::Error::from)?;
        self.port.write_all(format!("{command}\r").as_bytes())
    }

    fn exchange(&mut self, command: &str, timeout: Duration) -> Result<String> {
        self.send(command)?;
        self.read_until_prompt(timeout)
    }

    fn read_until_prompt(&mut self, timeout: Duration) -> Result<String> {
        let deadline = Instant::now() + timeout;
        let mut received = Vec::new();
        while !received.ends_with(PROMPT.as_bytes()) {
            if Instant::now() >= deadline {
                let message = format!(
                    "tinySA did not return its prompt. timeout: '{timeout:?}', received: '{}'",
                    String::from_utf8_lossy(&received)
                );
                return Err(io::Error::new(ErrorKind::TimedOut, message).into());
            }
            self.read_available(&mut received)?;
        }
        Ok(String::from_utf8_lossy(&received).into_owned())
    }

    fn discard_until_quiet(&mut self) -> Result<()> {
        let deadline = Instant::now() + SYNCHRONIZE_TIMEOUT;
        let mut discarded = Vec::new();
        let mut last_received = Instant::now();
        while last_received.elapsed() < QUIET_PERIOD {
            if Instant::now() >= deadline {
                let message = format!(
                    "tinySA did not stop sending. timeout: '{SYNCHRONIZE_TIMEOUT:?}', received: '{}'",
                    String::from_utf8_lossy(&discarded)
                );
                return Err(io::Error::new(ErrorKind::TimedOut, message).into());
            }
            if self.read_available(&mut discarded)? > 0 {
                last_received = Instant::now();
            }
        }
        if !discarded.is_empty() {
            log::debug!(target: "meter", "Discarded unsolicited tinySA output. received: '{}'", String::from_utf8_lossy(&discarded).escape_debug());
        }
        Ok(())
    }

    fn read_available(&mut self, received: &mut Vec<u8>) -> Result<usize> {
        let mut chunk = [0u8; 4096];
        match self.port.read(&mut chunk) {
            Ok(0) => {
                let message = "tinySA closed the connection";
                Err(io::Error::new(ErrorKind::UnexpectedEof, message).into())
            }
            Ok(n) => {
                received.extend_from_slice(&chunk[..n]);
                Ok(n)
            }
            Err(e) if e.kind() == ErrorKind::TimedOut => Ok(0),
            Err(e) => Err(e.into()),
        }
    }
}

/// The reply in `received` if it starts with the echo of `command`.
fn reply_to<'a>(command: &str, received: &'a str) -> Option<&'a str> {
    let without_prompt = received.strip_suffix(PROMPT)?;
    let (echo, reply) = without_prompt.split_once("\r\n")?;
    (echo == command).then_some(reply)
}

fn is_unknown_command(command: &str, reply: &str) -> bool {
    let name = command.split_whitespace().next().unwrap_or_default();
    reply.lines().any(|line| line == format!("{name}?"))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn unknown_command_reply_is_detected() {
        assert!(is_unknown_command("bogus 1", "bogus?\r\n"));
        assert!(!is_unknown_command("version", "tinySA4_v1.4\r\n"));
    }

    #[test]
    fn reply_follows_the_echoed_command() {
        let received = "attenuate\r\nusage: attenuate 0..31|auto\r\n30\r\nch> ";
        assert_eq!(
            reply_to("attenuate", received),
            Some("usage: attenuate 0..31|auto\r\n30\r\n")
        );
    }

    #[test]
    fn empty_reply_is_accepted() {
        assert_eq!(reply_to("attenuate 30", "attenuate 30\r\nch> "), Some(""));
    }

    #[test]
    fn late_prompt_of_an_earlier_command_is_rejected() {
        assert_eq!(reply_to("data 2", "\r\nch> "), None);
    }

    #[test]
    fn banner_after_a_replug_is_rejected() {
        assert_eq!(reply_to("version", "\r\ntinySA Shell\r\nch> "), None);
    }

    #[test]
    fn reply_to_another_command_is_rejected() {
        assert_eq!(reply_to("data 2", "scan\r\nch> "), None);
    }

    #[test]
    fn reply_without_prompt_is_rejected() {
        assert_eq!(reply_to("scan", "scan\r\n"), None);
    }
}
