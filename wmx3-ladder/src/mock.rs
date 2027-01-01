//! Memory and a one-axis machine without WMX3, for the clamp-transfer program.
//! It follows the same handshake as machine/main.cpp, but it is not a model of WMX3.
use crate::runtime::{Backend, Result};
use std::time::Duration;

const TO: usize = 2048;
const FROM: usize = 2112;

pub struct Mock {
    pub inputs: [u8; 8],
    pub outputs: [u8; 8],
    pub memory: Vec<u8>,
    pub position: f64,
    pub connected: bool,
    /// False stops the heartbeat of the machine.
    pub machine_alive: bool,
    started: bool,
    done: bool,
    /// Every write to user memory, to check that nothing else is touched.
    pub written: Vec<(usize, usize)>,
}

impl Mock {
    pub fn new() -> Mock {
        Mock { inputs: [0; 8], outputs: [0; 8], memory: vec![0; 4096], position: 0.0, connected: true,
               machine_alive: true, started: false, done: false, written: vec![] }
    }
    fn int(&self, at: usize) -> i32 {
        i32::from_le_bytes(self.memory[at..at + 4].try_into().unwrap())
    }
    fn link(&self) -> Result<()> {
        if self.connected { Ok(()) } else { Err("not communicating".into()) }
    }
}

impl Backend for Mock {
    fn read_inputs(&mut self, at: usize, data: &mut [u8]) -> Result<()> {
        self.link()?;
        data.copy_from_slice(&self.inputs[at..at + data.len()]);
        Ok(())
    }
    fn write_outputs(&mut self, at: usize, data: &[u8]) -> Result<()> {
        self.link()?;
        self.outputs[at..at + data.len()].copy_from_slice(data);
        Ok(())
    }
    fn read_memory(&mut self, at: usize, data: &mut [u8]) -> Result<()> {
        data.copy_from_slice(&self.memory[at..at + data.len()]);
        Ok(())
    }
    fn write_memory(&mut self, at: usize, data: &[u8]) -> Result<()> {
        self.memory[at..at + data.len()].copy_from_slice(data);
        if self.written.len() < 100 {
            self.written.push((at, data.len()));
        }
        Ok(())
    }
    fn set_virtual_input(&mut self, at: usize, bit: u8, on: bool) -> Result<()> {
        self.link()?;
        self.inputs[at] = self.inputs[at] & !(1 << bit) | (on as u8) << bit;
        Ok(())
    }
    fn advance(&mut self, dt: Duration) {
        if !self.machine_alive {
            return;
        }
        let request = self.memory[TO + 4] & 1 == 1;
        if !request {
            (self.started, self.done) = (false, false);
        } else if !self.done {
            self.started = true;
            let (target, step) = (self.int(TO + 8) as f64, self.int(TO + 12) as f64 * dt.as_secs_f64());
            self.position += (target - self.position).clamp(-step, step);
            self.done = self.position == target;
        }
        let busy = self.started && !self.done;
        self.memory[FROM + 4] = 1 | (busy as u8) << 1 | (self.done as u8) << 2;
        let position = (self.position as i32).to_le_bytes();
        self.memory[FROM + 12..FROM + 16].copy_from_slice(&position);
        let number = (self.int(FROM) as u32).wrapping_add(2).to_le_bytes();
        self.memory[FROM..FROM + 4].copy_from_slice(&number);
    }
}
