//! A local transport for the stock NAT, using its public QueueTransport ABI.
use esp_soc::nat::{HostEvent, Nat, QueueHandle, QueueTransport};
use std::io::{self, Read, Write};
use std::net::Shutdown;
use std::os::unix::net::UnixStream;
use std::sync::{Arc, atomic::{AtomicBool, Ordering}};
use std::thread;
use std::time::Duration;

pub fn attach(path: &str, log: bool) -> io::Result<Nat> {
    let stream = UnixStream::connect(path)?;
    let writer = stream.try_clone()?;
    let (transport, queue) = QueueTransport::new();
    let closed = Arc::new(AtomicBool::new(false));
    let finished = closed.clone();
    let outbound = queue.clone();
    thread::spawn(move || {
        let mut writer = writer;
        let mut bytes = Vec::new();
        while !finished.load(Ordering::Acquire) {
            if outbound.take_ops(&mut bytes) > 0 && writer.write_all(&bytes).is_err() { break; }
            thread::sleep(Duration::from_millis(1));
        }
        let _ = writer.shutdown(Shutdown::Both);
    });
    thread::spawn(move || {
        if let Err(error) = receive(stream, queue) { eprintln!("[net] relay closed: {error}"); }
        closed.store(true, Ordering::Release);
    });
    Ok(Nat::with_transport(log, Box::new(transport)))
}

fn receive(mut socket: UnixStream, queue: QueueHandle) -> io::Result<()> {
    loop {
        let mut header = [0;16];
        socket.read_exact(&mut header)?;
        let word = |at: usize| u32::from_le_bytes(header[at..at+4].try_into().unwrap());
        let (kind,id,arg,len) = (word(0),word(4),word(8),word(12) as usize);
        if len > esp_soc::nat::queue::TCP_RX_MAX { return Err(io::Error::other("oversize relay event")); }
        let mut data = vec![0;len];
        socket.read_exact(&mut data)?;
        let mut remaining = data.as_slice();
        loop {
            let event = HostEvent::from_abi(kind,id,arg,remaining).ok_or_else(|| io::Error::other("invalid relay event"))?;
            let consumed = queue.event(event) as usize;
            if kind != esp_soc::nat::queue::ev::TCP_DATA || consumed >= remaining.len() { break; }
            remaining = &remaining[consumed..];
            thread::sleep(Duration::from_millis(1));
        }
    }
}
