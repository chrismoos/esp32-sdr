//! A byte stream with a bounded buffer, like a USB serial port that refuses data when it is full.

use std::collections::VecDeque;
use std::io::{self, Read, Write};
use std::sync::{Arc, Condvar, Mutex, PoisonError};
use std::time::Duration;

const TIMEOUT: Duration = Duration::from_millis(20);

#[derive(Default)]
struct State {
    data: VecDeque<u8>,
    closed: bool,
}

struct Pipe {
    state: Mutex<State>,
    changed: Condvar,
    capacity: usize,
}

pub(crate) struct Sender(Arc<Pipe>);
pub(crate) struct Receiver(Arc<Pipe>);

pub(crate) fn pipe(capacity: usize) -> (Sender, Receiver) {
    let pipe = Arc::new(Pipe {
        state: Mutex::default(),
        changed: Condvar::new(),
        capacity,
    });
    (Sender(pipe.clone()), Receiver(pipe))
}

impl Pipe {
    fn close(&self) {
        self.state
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .closed = true;
        self.changed.notify_all();
    }

    fn wait(&self, until: impl Fn(&State) -> bool) -> io::Result<std::sync::MutexGuard<'_, State>> {
        let state = self.state.lock().unwrap_or_else(PoisonError::into_inner);
        let (state, timeout) = self
            .changed
            .wait_timeout_while(state, TIMEOUT, |state| !state.closed && !until(state))
            .unwrap_or_else(PoisonError::into_inner);
        if timeout.timed_out() {
            return Err(io::ErrorKind::TimedOut.into());
        }
        Ok(state)
    }
}

impl Sender {
    pub fn room(&self) -> usize {
        let state = self.0.state.lock().unwrap_or_else(PoisonError::into_inner);
        self.0.capacity - state.data.len()
    }
}

impl Write for Sender {
    fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
        let mut state = self.0.wait(|state| state.data.len() < self.0.capacity)?;
        if state.closed {
            return Err(io::ErrorKind::BrokenPipe.into());
        }
        let count = bytes.len().min(self.0.capacity - state.data.len());
        state.data.extend(&bytes[..count]);
        self.0.changed.notify_all();
        Ok(count)
    }

    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

impl Receiver {
    pub fn is_empty(&self) -> bool {
        let state = self.0.state.lock().unwrap_or_else(PoisonError::into_inner);
        state.data.is_empty() && !state.closed
    }
}

impl Read for Receiver {
    fn read(&mut self, buffer: &mut [u8]) -> io::Result<usize> {
        let mut state = self.0.wait(|state| !state.data.is_empty())?;
        let count = state.data.read(buffer)?;
        self.0.changed.notify_all();
        Ok(count)
    }
}

impl Drop for Sender {
    fn drop(&mut self) {
        self.0.close();
    }
}

impl Drop for Receiver {
    fn drop(&mut self) {
        self.0.close();
    }
}
