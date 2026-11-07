//! Concurrent aggregation of independent stop sources for the GPS observer.

use std::collections::BTreeSet;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::Duration;

use crate::status_channel::StatusClient;

#[derive(Default)]
pub struct StopReasons {
    active: Mutex<BTreeSet<String>>,
}

impl StopReasons {
    /// Returns 0 if unchanged, 1 if reasons changed and remain active, or 2 if
    /// the last active reason was cleared.
    pub fn set(&self, reason: &str, active: bool) -> u32 {
        let Ok(mut reasons) = self.active.lock() else { return 0; };
        let changed = if active { reasons.insert(reason.to_owned()) } else { reasons.remove(reason) };
        if !changed { 0 } else if reasons.is_empty() { 2 } else { 1 }
    }

    pub fn joined(&self) -> String {
        self.active.lock().map(|reasons| reasons.iter().cloned().collect::<Vec<_>>().join(","))
            .unwrap_or_default()
    }
}

pub struct StopBroadcaster {
    reasons: Arc<StopReasons>,
    client: Arc<StatusClient>,
    stopping: Arc<AtomicBool>,
    heartbeat_thread: Option<JoinHandle<()>>,
}

impl StopBroadcaster {
    pub fn new(host: String, port: u16, retry_s: f64, heartbeat_s: f64) -> Result<Self, &'static str> {
        if !heartbeat_s.is_finite() || heartbeat_s <= 0.0 || heartbeat_s > 86_400.0 {
            return Err("heartbeat interval must be finite and in (0, 86400]");
        }

        let reasons = Arc::new(StopReasons::default());
        let client = Arc::new(StatusClient::connect_loop(host, port, retry_s));
        let stopping = Arc::new(AtomicBool::new(false));
        let worker_reasons = Arc::clone(&reasons);
        let worker_client = Arc::clone(&client);
        let worker_stopping = Arc::clone(&stopping);
        let interval = Duration::from_secs_f64(heartbeat_s);
        let heartbeat_thread = thread::spawn(move || {
            while !worker_stopping.load(Ordering::Acquire) {
                thread::park_timeout(interval);
                if worker_stopping.load(Ordering::Acquire) {
                    break;
                }
                let active_reasons = worker_reasons.joined();
                if !active_reasons.is_empty() {
                    worker_client.send("DUR", Some(&active_reasons));
                }
            }
        });

        Ok(Self {
            reasons,
            client,
            stopping,
            heartbeat_thread: Some(heartbeat_thread),
        })
    }

    pub fn set(&self, reason: &str, active: bool) -> (u32, String) {
        let transition = self.reasons.set(reason, active);
        let joined = self.reasons.joined();
        match transition {
            1 => {
                self.client.send("DUR", Some(&joined));
            }
            2 => {
                self.client.send("SERBEST", None);
            }
            _ => {}
        }
        (transition, joined)
    }

    pub fn shutdown(&mut self) {
        self.stopping.store(true, Ordering::Release);
        if let Some(worker) = self.heartbeat_thread.take() {
            worker.thread().unpark();
            let _ = worker.join();
        }
    }
}

impl Drop for StopBroadcaster {
    fn drop(&mut self) {
        self.shutdown();
    }
}

#[cfg(test)]
mod tests {
    use super::{StopBroadcaster, StopReasons};
    use std::io::{BufRead, BufReader};
    use std::net::TcpListener;
    use std::sync::mpsc;
    use std::time::Duration;

    #[test]
    fn stop_is_held_until_every_reason_is_cleared() {
        let reasons = StopReasons::default();

        assert_eq!(reasons.set("obstacle", true), 1);
        assert_eq!(reasons.set("red_light", true), 1);
        assert_eq!(reasons.set("obstacle", false), 1);
        assert_eq!(reasons.joined(), "red_light");
        assert_eq!(reasons.set("red_light", false), 2);
        assert_eq!(reasons.joined(), "");
    }

    #[test]
    fn broadcaster_sends_transitions_for_all_active_reasons() {
        let listener = TcpListener::bind(("127.0.0.1", 0)).unwrap();
        let port = listener.local_addr().unwrap().port();
        let (connected_tx, connected_rx) = mpsc::channel();
        let (message_tx, message_rx) = mpsc::channel();
        let server = std::thread::spawn(move || {
            let (stream, _) = listener.accept().unwrap();
            connected_tx.send(()).unwrap();
            for line in BufReader::new(stream).lines().take(4) {
                message_tx.send(line.unwrap()).unwrap();
            }
        });
        let mut broadcaster =
            StopBroadcaster::new("127.0.0.1".to_owned(), port, 0.05, 60.0).unwrap();
        connected_rx
            .recv_timeout(Duration::from_secs(3))
            .unwrap();

        assert_eq!(broadcaster.set("obstacle", true).0, 1);
        assert_eq!(broadcaster.set("red_light", true).0, 1);
        assert_eq!(broadcaster.set("obstacle", false).0, 1);
        assert_eq!(broadcaster.set("red_light", false).0, 2);

        let messages = (0..4)
            .map(|_| message_rx.recv_timeout(Duration::from_secs(2)).unwrap())
            .collect::<Vec<_>>();
        assert!(messages[0].contains("\"durum\":\"DUR\""));
        assert!(messages[1].contains("obstacle,red_light"));
        assert!(messages[2].contains("\"durum\":\"DUR\""));
        assert!(messages[3].contains("\"durum\":\"SERBEST\""));

        broadcaster.shutdown();
        server.join().unwrap();
    }
}
