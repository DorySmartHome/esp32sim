//! Synchronous guest bus transactions share the board socket. The emulation thread
//! completes one transaction before it advances either the CPU or another peripheral.
use super::{hex_decode, hex_encode, BoardEdge, BoardModel, Json, SocketBoard, VirtualCycle};
use esp_periph::i2c::I2cDevice;
use std::{cell::RefCell, rc::Rc};

pub struct PeripheralBoard(Rc<RefCell<SocketBoard>>);

impl PeripheralBoard {
    pub fn new(board: SocketBoard) -> Self {
        Self(Rc::new(RefCell::new(board)))
    }
}

impl BoardModel for PeripheralBoard {
    fn name(&self) -> &'static str { "socket" }
    fn uses_gpio_edges(&self) -> bool { true }
    fn gpio_output_at(&mut self, cycle: VirtualCycle, changes: &[(u8,bool)], enabled: u64, output: u64) {
        self.0.borrow_mut().gpio_output_at(cycle, changes, enabled, output);
    }
    fn next_deadline(&self) -> Option<VirtualCycle> { self.0.borrow().next_deadline() }
    fn advance_to(&mut self, cycle: VirtualCycle) { self.0.borrow_mut().advance_to(cycle); }
    fn take_edges(&mut self) -> Vec<BoardEdge> { self.0.borrow_mut().take_edges() }
    fn released_inputs(&mut self) -> Vec<u8> { self.0.borrow_mut().released_inputs() }
    fn input_levels(&self) -> Vec<(u8,bool)> { self.0.borrow().input_levels() }
    fn guest_reset(&mut self, cycle: VirtualCycle, cause: u32) { self.0.borrow_mut().guest_reset(cycle, cause); }
    fn report(&self) -> String { self.0.borrow().report() }

    fn spi_transfer(&mut self, host: u8, tx: &[u8], rx_len: usize) -> Vec<u8> {
        let mut board = self.0.borrow_mut();
        if board.failed.is_none() && board.spi_hosts.contains(&host) {
            let time = board.ns(board.now);
            let request = format!(r#"{{"type":"spi","t":{time},"host":{host},"tx":"{}","rx_len":{rx_len}}}"#, hex_encode(tx));
            let result = board.exchange(&request, "spi_result").and_then(|reply| {
                hex_decode(reply.str_or("rx", "")).filter(|bytes| bytes.len() == rx_len)
                    .ok_or_else(|| "SPI reply length mismatch".to_owned())
            });
            match result {
                Ok(bytes) => return bytes,
                Err(error) => board.fail(error),
            }
        }
        vec![0xff; rx_len]
    }

    fn i2c_devices(&mut self) -> Vec<(u8, u8, Box<dyn I2cDevice>)> {
        self.0.borrow().i2c_addresses.iter().map(|&(bus, address)| {
            let device: Box<dyn I2cDevice> = Box::new(PeerDevice { board: Rc::clone(&self.0), bus, address });
            (bus, address, device)
        }).collect()
    }
}

struct PeerDevice { board: Rc<RefCell<SocketBoard>>, bus: u8, address: u8 }
impl PeerDevice {
    fn exchange(&mut self, op: &str, value: u8) -> Option<Json> {
        let mut board = self.board.borrow_mut();
        if board.failed.is_some() { return None; }
        let request = format!(r#"{{"type":"i2c","t":{},"bus":{},"address":{},"op":"{op}","value":{value}}}"#,
            board.ns(board.now), self.bus, self.address);
        match board.exchange(&request, "i2c_result") {
            Ok(reply) => Some(reply),
            Err(error) => { board.fail(error); None }
        }
    }
    fn ack(&mut self, op: &str, value: u8) -> bool {
        self.exchange(op, value).is_some_and(|reply| matches!(reply.get("ack"), Some(Json::Bool(true))))
    }
}
impl I2cDevice for PeerDevice {
    fn start(&mut self, read: bool) -> bool { self.ack("start", u8::from(read)) }
    fn write(&mut self, value: u8) -> bool { self.ack("write", value) }
    fn read(&mut self) -> u8 {
        self.exchange("read", 0).and_then(|reply| u8::try_from(reply.i64_or("value",-1)).ok()).unwrap_or(0xff)
    }
    fn stop(&mut self) { self.exchange("stop", 0); }
}
