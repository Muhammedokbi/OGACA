//! TCP DUR/SERBEST channel used between the ZED observer and GPS controller.

use std::io::{self, Read, Write};
use std::net::{Shutdown, SocketAddr, TcpListener, TcpStream, ToSocketAddrs};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

#[derive(Default)]
struct StatusState {
    stop: bool,
    reason: Option<String>,
    received_at: Option<Instant>,
}

pub struct StatusServer {
    stop: Arc<AtomicBool>,
    state: Arc<Mutex<StatusState>>,
    stale_after: Duration,
    thread: Option<JoinHandle<()>>,
}

impl StatusServer {
    pub fn bind(host: &str, port: u16, stale_after_s: f64) -> io::Result<Self> {
        if !stale_after_s.is_finite() || stale_after_s < 0.0 {
            return Err(io::Error::new(io::ErrorKind::InvalidInput, "invalid stale timeout"));
        }
        let listener = TcpListener::bind((host, port))?;
        listener.set_nonblocking(true)?;
        let stop = Arc::new(AtomicBool::new(false));
        let state = Arc::new(Mutex::new(StatusState::default()));
        let thread_stop = Arc::clone(&stop);
        let thread_state = Arc::clone(&state);
        let stale_after = Duration::from_secs_f64(stale_after_s.min(86_400.0));
        let worker = thread::spawn(move || {
            while !thread_stop.load(Ordering::Relaxed) {
                match listener.accept() {
                    Ok((stream, _)) => handle_client(stream, &thread_stop, &thread_state),
                    Err(error) if error.kind() == io::ErrorKind::WouldBlock => {
                        thread::sleep(Duration::from_millis(20));
                    }
                    Err(_) => break,
                }
            }
        });
        Ok(Self { stop, state, stale_after, thread: Some(worker) })
    }

    pub fn current(&self) -> (bool, Option<String>) {
        let Ok(state) = self.state.lock() else { return (false, None); };
        let fresh = state.received_at.map_or(false, |received| received.elapsed() <= self.stale_after);
        if fresh { (state.stop, state.reason.clone()) } else { (false, None) }
    }

    pub fn shutdown(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(worker) = self.thread.take() { let _ = worker.join(); }
    }
}

impl Drop for StatusServer { fn drop(&mut self) { self.shutdown(); } }

fn handle_client(mut stream: TcpStream, stop: &AtomicBool, state: &Mutex<StatusState>) {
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
                        if let Ok(text) = std::str::from_utf8(&line) { apply_status_line(text, state); }
                        line.clear();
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

fn apply_status_line(line: &str, state: &Mutex<StatusState>) {
    let Some(status) = json_string_field(line, "durum") else { return; };
    if status != "DUR" && status != "SERBEST" { return; }
    let reason = json_string_field(line, "sebep");
    if let Ok(mut state) = state.lock() {
        state.stop = status == "DUR";
        state.reason = reason;
        state.received_at = Some(Instant::now());
    }
}

pub(crate) fn json_string_field(json: &str, key: &str) -> Option<String> {
    let json = json.trim();
    if !json.starts_with('{') || !json.ends_with('}') { return None; }
    let quoted_key = format!("\"{key}\"");
    let start = json.find(&quoted_key)? + quoted_key.len();
    let tail = json[start..].trim_start();
    let tail = tail.strip_prefix(':')?.trim_start();
    if tail.starts_with("null") { return None; }
    let mut chars = tail.chars();
    if chars.next()? != '"' { return None; }
    let mut result = String::new();
    let mut escaped = false;
    for character in chars {
        if escaped {
            result.push(match character { 'n' => '\n', 'r' => '\r', 't' => '\t', other => other });
            escaped = false;
        } else if character == '\\' {
            escaped = true;
        } else if character == '"' {
            return Some(result);
        } else {
            result.push(character);
        }
    }
    None
}

struct ClientState { stream: Mutex<Option<TcpStream>> }

pub struct StatusClient {
    stop: Arc<AtomicBool>,
    state: Arc<ClientState>,
    worker: Option<JoinHandle<()>>,
}

impl StatusClient {
    pub fn connect_loop(host: String, port: u16, retry_s: f64) -> Self {
        let stop = Arc::new(AtomicBool::new(false));
        let state = Arc::new(ClientState { stream: Mutex::new(None) });
        let worker_stop = Arc::clone(&stop);
        let worker_state = Arc::clone(&state);
        let retry = Duration::from_secs_f64(if retry_s.is_finite() { retry_s.clamp(0.05, 60.0) } else { 2.0 });
        let worker = thread::spawn(move || {
            while !worker_stop.load(Ordering::Relaxed) {
                let connected = worker_state.stream.lock().map(|stream| stream.is_some()).unwrap_or(false);
                if !connected {
                    let addresses = (host.as_str(), port).to_socket_addrs().ok();
                    let connection = addresses.into_iter().flatten().find_map(|address: SocketAddr| {
                        TcpStream::connect_timeout(&address, Duration::from_secs(2)).ok()
                    });
                    if let Some(stream) = connection {
                        let _ = stream.set_nodelay(true);
                        if let Ok(mut current) = worker_state.stream.lock() {
                            if !worker_stop.load(Ordering::Relaxed) { *current = Some(stream); }
                        }
                    }
                }
                sleep_interruptible(retry, &worker_stop);
            }
        });
        Self { stop, state, worker: Some(worker) }
    }

    pub fn send(&self, status: &str, reason: Option<&str>) -> bool {
        if status != "DUR" && status != "SERBEST" { return false; }
        let packet = format!("{{\"durum\":\"{status}\",\"sebep\":{}}}\n",
            reason.map(|value| format!("\"{}\"", json_escape(value))).unwrap_or_else(|| "null".to_owned()));
        let Ok(mut slot) = self.state.stream.lock() else { return false; };
        let Some(stream) = slot.as_mut() else { return false; };
        if stream.write_all(packet.as_bytes()).is_ok() { true }
        else {
            let _ = stream.shutdown(Shutdown::Both);
            *slot = None;
            false
        }
    }

    pub fn shutdown(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Ok(mut slot) = self.state.stream.lock() {
            if let Some(stream) = slot.take() { let _ = stream.shutdown(Shutdown::Both); }
        }
        if let Some(worker) = self.worker.take() { let _ = worker.join(); }
    }
}

impl Drop for StatusClient { fn drop(&mut self) { self.shutdown(); } }

fn sleep_interruptible(duration: Duration, stop: &AtomicBool) {
    let deadline = Instant::now() + duration;
    while !stop.load(Ordering::Relaxed) && Instant::now() < deadline {
        thread::sleep(Duration::from_millis(50).min(deadline.saturating_duration_since(Instant::now())));
    }
}

fn json_escape(value: &str) -> String {
    let mut escaped = String::with_capacity(value.len());
    for character in value.chars() {
        match character {
            '"' => escaped.push_str("\\\""),
            '\\' => escaped.push_str("\\\\"),
            '\n' => escaped.push_str("\\n"),
            '\r' => escaped.push_str("\\r"),
            '\t' => escaped.push_str("\\t"),
            other if other < ' ' => escaped.push(' '),
            other => escaped.push(other),
        }
    }
    escaped
}
