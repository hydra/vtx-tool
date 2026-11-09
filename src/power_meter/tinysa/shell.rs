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

    /// Flushes any partly typed line and the power-on banner so the next reply starts clean.
    fn synchronize(&mut self) -> Result<()> {
        self.send("")?;
        self.read_until_prompt(SYNCHRONIZE_TIMEOUT)?;
        Ok(())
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
    pub(super) fn query(&mut self, command: &str, timeout: Duration) -> Result<String> {
        self.send(command)?;
        let received = self.read_until_prompt(timeout)?;
        let without_prompt = &received[..received.len() - PROMPT.len()];
        let reply = without_prompt
            .split_once("\r\n")
            .map_or("", |(_echo, reply)| reply);
        Ok(reply.to_string())
    }

    pub(super) fn send(&mut self, command: &str) -> io::Result<()> {
        self.port
            .clear(ClearBuffer::Input)
            .map_err(io::Error::from)?;
        self.port.write_all(format!("{command}\r").as_bytes())
    }

    fn read_until_prompt(&mut self, timeout: Duration) -> Result<String> {
        let deadline = Instant::now() + timeout;
        let mut received = Vec::new();
        let mut chunk = [0u8; 4096];
        while !received.ends_with(PROMPT.as_bytes()) {
            if Instant::now() >= deadline {
                let message = format!(
                    "tinySA did not return its prompt. timeout: '{timeout:?}', received: '{}'",
                    String::from_utf8_lossy(&received)
                );
                return Err(io::Error::new(ErrorKind::TimedOut, message).into());
            }
            match self.port.read(&mut chunk) {
                Ok(0) => {
                    let message = "tinySA closed the connection";
                    return Err(io::Error::new(ErrorKind::UnexpectedEof, message).into());
                }
                Ok(n) => received.extend_from_slice(&chunk[..n]),
                Err(e) if e.kind() == ErrorKind::TimedOut => continue,
                Err(e) => return Err(e.into()),
            }
        }
        Ok(String::from_utf8_lossy(&received).into_owned())
    }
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
}
