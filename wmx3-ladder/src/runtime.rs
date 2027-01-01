//! One scan: read everything, run the ladder, write everything.
use crate::engine::{Engine, Flow, Value};
use crate::program::{Area, Place, Program};
use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use std::time::Duration;

pub type Result<T> = std::result::Result<T, String>;

pub trait Backend: Send {
    fn read_inputs(&mut self, at: usize, data: &mut [u8]) -> Result<()>;
    fn write_outputs(&mut self, at: usize, data: &[u8]) -> Result<()>;
    fn read_memory(&mut self, at: usize, data: &mut [u8]) -> Result<()>;
    fn write_memory(&mut self, at: usize, data: &[u8]) -> Result<()>;
    /// Simulation only.
    fn set_virtual_input(&mut self, at: usize, bit: u8, on: bool) -> Result<()>;
    /// Lets a mock machine move. Real backends ignore it.
    fn advance(&mut self, _dt: Duration) {}
    /// Called once at the end. The web thread keeps the backend from being dropped.
    fn close(&mut self) {}
}

/// Virtual inputs for a run without hardware.
#[derive(Clone, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Sim {
    #[serde(default)]
    pub initially_on: Vec<String>,
    /// Inputs that follow an output after a delay, like a cylinder sensor.
    #[serde(default)]
    pub follow: Vec<Follow>,
}
#[derive(Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Follow {
    pub input: String,
    pub output: String,
    pub delay_ms: i64,
}

struct VirtualInput {
    tag: String,
    place: (usize, u8),
    follow: Option<(String, i64)>,
    /// Set from the screen. An input that follows an output goes back to it when this is None.
    manual: Option<bool>,
    now: bool,
    written: Option<bool>,
    waited_us: i64,
}

#[derive(Clone, PartialEq, Debug, Serialize)]
#[serde(tag = "state", content = "reason", rename_all = "snake_case")]
pub enum State {
    /// Nothing has worked yet, for example because the device cannot be read.
    Waiting(String),
    Running,
    /// Stays until somebody restarts the ladder. Nothing is written meanwhile.
    Fault(String),
}

#[derive(Clone, Serialize)]
pub struct Snapshot {
    pub state: State,
    pub scans: u64,
    pub scan_us: u64,
    pub max_scan_us: u64,
    pub max_gap_us: u64,
    pub values: HashMap<String, Value>,
    pub flow: HashMap<String, Flow>,
    pub virtual_inputs: Vec<(String, Option<bool>, bool)>,
}

pub struct Runtime<B> {
    pub backend: B,
    pub engine: Engine,
    pub state: State,
    virtual_inputs: Vec<VirtualInput>,
    from_machine: Vec<u8>,
    peer_number: Option<u32>,
    peer_age_us: i64,
    peer_ok: bool,
    number: Option<u32>,
    scans: u64,
    scan_us: u64,
    max_scan_us: u64,
    max_gap_us: u64,
}

impl<B: Backend> Runtime<B> {
    pub fn new(program: Program, backend: B, sim: Option<Sim>) -> Result<Self> {
        let mut virtual_inputs = Vec::new();
        if let Some(sim) = sim {
            let known = |n: &String| program.tags.iter().any(|t| t.name == *n);
            if let Some(n) = sim.initially_on.iter().chain(sim.follow.iter().flat_map(|f| [&f.input, &f.output])).find(|n| !known(n)) {
                return Err(format!("simulation: unknown tag {n}"));
            }
            for tag in &program.tags {
                let Ok(Place::Input(o, b)) = program.place(tag) else { continue };
                let follow = sim.follow.iter().find(|f| f.input == tag.name).map(|f| (f.output.clone(), f.delay_ms * 1000));
                let on = sim.initially_on.contains(&tag.name);
                virtual_inputs.push(VirtualInput {
                    tag: tag.name.clone(), place: (program.areas.inputs.at + o, b),
                    manual: follow.is_none().then_some(on), follow, now: on, written: None, waited_us: 0,
                });
            }
        }
        Ok(Runtime {
            from_machine: vec![0; program.areas.from_machine.size],
            engine: Engine::new(program), backend, state: State::Waiting("starting".into()), virtual_inputs,
            peer_number: None, peer_age_us: 0, peer_ok: false, number: None,
            scans: 0, scan_us: 0, max_scan_us: 0, max_gap_us: 0,
        })
    }

    /// `dt` is the time since the previous call.
    pub fn tick(&mut self, dt: Duration) {
        self.backend.advance(dt);
        if matches!(self.state, State::Fault(_)) {
            return;
        }
        let begin = std::time::Instant::now();
        match self.scan(dt.as_micros() as i64) {
            Ok(()) => {
                if self.scans > 0 {
                    self.max_gap_us = self.max_gap_us.max(dt.as_micros() as u64);
                }
                self.state = State::Running;
                self.scans += 1;
                self.scan_us = begin.elapsed().as_micros() as u64;
                self.max_scan_us = self.max_scan_us.max(self.scan_us);
            }
            Err(e) if self.scans > 0 => self.state = State::Fault(e),
            Err(e) => self.state = State::Waiting(e),
        }
    }

    fn scan(&mut self, dt_us: i64) -> Result<()> {
        let areas = self.engine.program.areas.clone();
        self.move_virtual_inputs(dt_us)?;
        let mut inputs = vec![0; areas.inputs.size];
        self.backend.read_inputs(areas.inputs.at, &mut inputs)?;
        // WMX3 accepts virtual inputs before communication starts, but they do not last. Write those again.
        for v in &mut self.virtual_inputs {
            if (inputs[v.place.0 - areas.inputs.at] >> v.place.1 & 1 == 1) != v.now {
                v.written = None;
            }
        }
        self.read_block(areas.from_machine, dt_us)?;

        self.engine.scan(&inputs, &self.from_machine, self.peer_ok, dt_us);

        let mut outputs = vec![0; areas.outputs.size];
        let mut block = vec![0; areas.to_machine.size];
        self.engine.outputs(&mut outputs, &mut block);
        self.backend.write_outputs(areas.outputs.at, &outputs)?;
        self.write_block(areas.to_machine, &block)
    }

    /// Keeps the previous values when the machine is in the middle of an update.
    fn read_block(&mut self, area: Area, dt_us: i64) -> Result<()> {
        self.peer_age_us += dt_us;
        for _ in 0..10 {
            let (mut before, mut after) = ([0; 4], [0; 4]);
            let mut copy = vec![0; area.size];
            self.backend.read_memory(area.at, &mut before)?;
            self.backend.read_memory(area.at, &mut copy)?;
            self.backend.read_memory(area.at, &mut after)?;
            let number = u32::from_le_bytes(before);
            if before != after || number % 2 != 0 {
                continue;
            }
            self.from_machine = copy;
            // A number left behind by a dead application does not count as alive.
            if self.peer_number.replace(number).is_some_and(|last| last != number) {
                self.peer_age_us = 0;
                self.peer_ok = true;
            }
            break;
        }
        if self.peer_age_us > self.engine.program.peer_timeout_ms as i64 * 1000 {
            self.peer_ok = false;
        }
        Ok(())
    }

    /// Odd while writing, even when complete. The changing number is also the heartbeat.
    fn write_block(&mut self, area: Area, block: &[u8]) -> Result<()> {
        let last = match self.number {
            Some(n) => n,
            None => {
                let mut old = [0; 4];
                self.backend.read_memory(area.at, &mut old)?;
                u32::from_le_bytes(old)
            }
        };
        let writing = last.wrapping_add(1) | 1;
        let complete = writing.wrapping_add(1);
        self.backend.write_memory(area.at, &writing.to_le_bytes())?;
        self.backend.write_memory(area.at + 4, &block[4..])?;
        self.backend.write_memory(area.at, &complete.to_le_bytes())?;
        self.number = Some(complete);
        Ok(())
    }

    fn move_virtual_inputs(&mut self, dt_us: i64) -> Result<()> {
        for v in &mut self.virtual_inputs {
            let (want, delay) = match (&v.manual, &v.follow) {
                (Some(on), _) => (*on, 0),
                (None, Some((output, delay))) => (self.engine.values[output].bit, *delay),
                (None, None) => (v.now, 0),
            };
            v.waited_us = if want == v.now { 0 } else { v.waited_us + dt_us };
            if v.waited_us >= delay {
                v.now = want;
            }
            if v.written != Some(v.now) {
                self.backend.set_virtual_input(v.place.0, v.place.1, v.now)?;
                v.written = Some(v.now);
            }
        }
        Ok(())
    }

    pub fn set_virtual_input(&mut self, tag: &str, manual: Option<bool>) -> Result<()> {
        let v = self.virtual_inputs.iter_mut().find(|v| v.tag == tag).ok_or(format!("{tag} is not a virtual input"))?;
        if manual.is_none() && v.follow.is_none() {
            return Err(format!("{tag} does not follow an output"));
        }
        v.manual = manual;
        Ok(())
    }

    /// Starts again with all relays, timers and counters cleared. Changed presets are kept.
    pub fn restart(&mut self) {
        self.engine = Engine::new(self.engine.program.clone());
        self.state = State::Waiting("restarting".into());
        (self.scans, self.max_scan_us, self.max_gap_us) = (0, 0, 0);
        (self.peer_ok, self.peer_number) = (false, None);
        self.virtual_inputs.iter_mut().for_each(|v| v.written = None);
    }

    pub fn snapshot(&self) -> Snapshot {
        Snapshot {
            state: self.state.clone(), scans: self.scans, scan_us: self.scan_us, max_scan_us: self.max_scan_us,
            max_gap_us: self.max_gap_us, values: self.engine.values.clone(), flow: self.engine.flow.clone(),
            virtual_inputs: self.virtual_inputs.iter().map(|v| (v.tag.clone(), v.follow.as_ref().and(v.manual), v.follow.is_some())).collect(),
        }
    }
}
