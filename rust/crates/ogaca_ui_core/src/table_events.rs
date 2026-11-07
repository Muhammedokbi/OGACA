//! Debounces repeated detections and keeps one pending traffic-sign event.

use std::collections::{BTreeMap, BTreeSet};
use std::io::{self, Read, Write};
use std::net::{Shutdown, TcpListener, TcpStream};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::thread::{self, JoinHandle};
use std::time::{Duration, SystemTime, UNIX_EPOCH};
use std::sync::Mutex;

#[derive(Default)]
pub struct TableEventFilter {
    state: Mutex<TableEventState>,
}

#[derive(Default)]
struct TableEventState {
    last_seen: BTreeMap<String, f64>,
    pending: bool,
}

impl TableEventFilter {
    /// Mirrors the listener contract: every accepted-class message updates
    /// its silence timer, while only a newly visible event enters the queue.
    pub fn observe(&self, name: &str, now: f64, silence_threshold_s: f64) -> bool {
        let Ok(mut state) = self.state.lock() else { return false; };
        let previous = state.last_seen.insert(name.to_owned(), now);
        if previous.map_or(false, |last| now - last < silence_threshold_s) || state.pending {
            return false;
        }
        state.pending = true;
        true
    }

    pub fn consume(&self) {
        if let Ok(mut state) = self.state.lock() { state.pending = false; }
    }
}

#[derive(Clone, Debug)]
pub struct TableEvent {
    pub name: String,
    pub timestamp_s: f64,
}

pub struct TableListener {
    stop: Arc<AtomicBool>,
    pending_event: Arc<Mutex<Option<TableEvent>>>,
    filter: Arc<TableEventFilter>,
    worker: Option<JoinHandle<()>>,
}

impl TableListener {
    pub fn bind(host: &str, port: u16, allowed_names: Option<Vec<String>>, silence_s: f64) -> io::Result<Self> {
        if !silence_s.is_finite() || silence_s < 0.0 {
            return Err(io::Error::new(io::ErrorKind::InvalidInput, "invalid table silence threshold"));
        }
        let listener = TcpListener::bind((host, port))?;
        listener.set_nonblocking(true)?;
        let stop = Arc::new(AtomicBool::new(false));
        let pending_event = Arc::new(Mutex::new(None));
        let filter = Arc::new(TableEventFilter::default());
        let allowed = allowed_names.map(|names| names.into_iter().collect::<BTreeSet<_>>());
        let worker_stop = Arc::clone(&stop);
        let worker_pending = Arc::clone(&pending_event);
        let worker_filter = Arc::clone(&filter);
        let silence_s = silence_s.min(86_400.0);
        let worker = thread::spawn(move || {
            while !worker_stop.load(Ordering::Relaxed) {
                match listener.accept() {
                    Ok((stream, _)) => table_client_loop(stream, &worker_stop, &worker_pending, &worker_filter, allowed.as_ref(), silence_s),
                    Err(error) if error.kind() == io::ErrorKind::WouldBlock => thread::sleep(Duration::from_millis(20)),
                    Err(_) => break,
                }
            }
        });
        Ok(Self { stop, pending_event, filter, worker: Some(worker) })
    }

    pub fn take(&self) -> Option<TableEvent> {
        let mut pending = self.pending_event.lock().ok()?;
        let event = pending.take()?;
        self.filter.consume();
        Some(event)
    }

    pub fn shutdown(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(worker) = self.worker.take() { let _ = worker.join(); }
    }
}

impl Drop for TableListener { fn drop(&mut self) { self.shutdown(); } }

fn table_client_loop(mut stream: TcpStream, stop: &AtomicBool,
    pending_event: &Mutex<Option<TableEvent>>, filter: &TableEventFilter,
    allowed_names: Option<&BTreeSet<String>>, silence_s: f64) {
    let _ = stream.set_read_timeout(Some(Duration::from_millis(200)));
    let mut bytes = [0_u8; 4096];
    let mut line = Vec::new();
    while !stop.load(Ordering::Relaxed) {
        match stream.read(&mut bytes) {
            Ok(0) => break,
            Ok(count) => {
                for byte in &bytes[..count] {
                    if *byte == b'\n' {
                        while matches!(line.last(), Some(b'\r' | b' ' | b'\t')) { line.pop(); }
                        if let Ok(text) = std::str::from_utf8(&line) {
                            accept_table_event(text, pending_event, filter, allowed_names, silence_s);
                        }
                        line.clear();
                        if stream.write_all(b"ACK\n").is_err() { let _ = stream.shutdown(Shutdown::Both); return; }
                    } else if line.len() < 65_536 {
                        line.push(*byte);
                    } else {
                        line.clear();
                    }
                }
            }
            Err(error) if matches!(error.kind(), io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut | io::ErrorKind::Interrupted) => continue,
            Err(_) => break,
        }
    }
    let _ = stream.shutdown(Shutdown::Both);
}

fn accept_table_event(text: &str, pending_event: &Mutex<Option<TableEvent>>,
    filter: &TableEventFilter, allowed_names: Option<&BTreeSet<String>>, silence_s: f64) {
    let Some(name) = crate::status_channel::json_string_field(text, "tabela") else { return; };
    if name.is_empty() || name.len() >= 4096
        || allowed_names.map_or(false, |allowed| !allowed.contains(&name)) { return; }
    let timestamp_s = SystemTime::now().duration_since(UNIX_EPOCH).unwrap_or_default().as_secs_f64();
    let Ok(mut pending) = pending_event.lock() else { return; };
    if !filter.observe(&name, timestamp_s, silence_s) { return; }
    *pending = Some(TableEvent { name, timestamp_s });
}
