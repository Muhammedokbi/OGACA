//! TCP phone command listener used by the operator interface.

use std::ffi::c_void;
use std::io::{self, Read};
use std::net::{Shutdown, SocketAddr, TcpListener, TcpStream, UdpSocket};
use std::process::Command;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::Duration;

pub type MessageCallback = unsafe extern "C" fn(*mut c_void, *const u8, usize);
pub type ConnectionCallback = unsafe extern "C" fn(*mut c_void, bool);

struct ActiveClient { id: u64, stream: TcpStream }

pub struct TcpServer {
    stop: Arc<AtomicBool>,
    active: Arc<Mutex<Option<ActiveClient>>>,
    listener_thread: Option<JoinHandle<()>>,
}

impl TcpServer {
    pub fn bind(port: u16, message_callback: Option<MessageCallback>, connection_callback: Option<ConnectionCallback>, user_data: usize) -> io::Result<Self> {
        let listener = TcpListener::bind(SocketAddr::from(([0, 0, 0, 0], port)))?;
        listener.set_nonblocking(true)?;
        let stop = Arc::new(AtomicBool::new(false));
        let active: Arc<Mutex<Option<ActiveClient>>> = Arc::new(Mutex::new(None));
        let thread_stop = Arc::clone(&stop);
        let thread_active = Arc::clone(&active);
        let next_id = Arc::new(AtomicU64::new(1));
        let listener_thread = thread::spawn(move || {
            while !thread_stop.load(Ordering::Relaxed) {
                match listener.accept() {
                    Ok((stream, _)) => {
                        let _ = stream.set_read_timeout(Some(Duration::from_millis(200)));
                        let id = next_id.fetch_add(1, Ordering::Relaxed);
                        if let Ok(mut slot) = thread_active.lock() {
                            if let Some(previous) = slot.take() { let _ = previous.stream.shutdown(Shutdown::Both); }
                            if let Ok(clone) = stream.try_clone() { *slot = Some(ActiveClient { id, stream: clone }); }
                        }
                        if let Some(callback) = connection_callback { unsafe { callback(user_data as *mut c_void, true); } }
                        let client_active = Arc::clone(&thread_active);
                        let client_stop = Arc::clone(&thread_stop);
                        thread::spawn(move || {
                            read_client(stream, id, client_active, client_stop, message_callback, connection_callback, user_data);
                        });
                    }
                    Err(error) if error.kind() == io::ErrorKind::WouldBlock => thread::sleep(Duration::from_millis(20)),
                    Err(_) => break,
                }
            }
        });
        Ok(Self { stop, active, listener_thread: Some(listener_thread) })
    }

    pub fn stop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Ok(mut active) = self.active.lock() {
            if let Some(client) = active.take() { let _ = client.stream.shutdown(Shutdown::Both); }
        }
        if let Some(listener) = self.listener_thread.take() { let _ = listener.join(); }
    }
}

impl Drop for TcpServer { fn drop(&mut self) { self.stop(); } }

fn read_client(mut stream: TcpStream, id: u64, active: Arc<Mutex<Option<ActiveClient>>>, stop: Arc<AtomicBool>, message_callback: Option<MessageCallback>, connection_callback: Option<ConnectionCallback>, user_data: usize) {
    let mut bytes = [0_u8; 256];
    let mut pending = Vec::new();
    while !stop.load(Ordering::Relaxed) {
        match stream.read(&mut bytes) {
            Ok(0) => break,
            Ok(count) => {
                for byte in &bytes[..count] {
                    if *byte == b'\n' {
                        while matches!(pending.last(), Some(b'\r' | b' ' | b'\t')) { pending.pop(); }
                        let start = pending.iter().position(|value| !matches!(value, b' ' | b'\t' | b'\r')).unwrap_or(pending.len());
                        if start < pending.len() {
                            if let Some(callback) = message_callback { unsafe { callback(user_data as *mut c_void, pending[start..].as_ptr(), pending.len() - start); } }
                        }
                        pending.clear();
                    } else if pending.len() < 16_384 { pending.push(*byte); }
                }
            }
            Err(error) if matches!(error.kind(), io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut | io::ErrorKind::Interrupted) => continue,
            Err(_) => break,
        }
    }
    let mut was_current = false;
    if let Ok(mut slot) = active.lock() {
        if slot.as_ref().map(|client| client.id) == Some(id) { slot.take(); was_current = true; }
    }
    let _ = stream.shutdown(Shutdown::Both);
    if was_current { if let Some(callback) = connection_callback { unsafe { callback(user_data as *mut c_void, false); } } }
}

pub fn local_ip_addresses() -> Vec<String> {
    if let Ok(output) = Command::new("hostname").arg("-I").output() {
        if output.status.success() {
            let mut addresses = String::from_utf8_lossy(&output.stdout).split_whitespace()
                .filter(|ip| *ip != "127.0.0.1").map(str::to_owned).collect::<Vec<_>>();
            addresses.sort(); addresses.dedup();
            if !addresses.is_empty() { return addresses; }
        }
    }
    let mut addresses = Vec::new();
    for destination in ["8.8.8.8:80", "1.1.1.1:80"] {
        if let Ok(socket) = UdpSocket::bind("0.0.0.0:0") {
            if socket.connect(destination).is_ok() {
                if let Ok(address) = socket.local_addr() {
                    let ip = address.ip().to_string();
                    if ip != "127.0.0.1" && !addresses.contains(&ip) { addresses.push(ip); }
                }
            }
        }
    }
    addresses.sort();
    addresses
}
