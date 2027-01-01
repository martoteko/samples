//! Runs the rungs from top to bottom. It knows nothing about WMX3.
use crate::program::*;
use serde::Serialize;
use std::collections::HashMap;

/// Timers and counters have both: `bit` is done, `int` is the elapsed time or the count.
#[derive(Clone, Copy, Default, PartialEq, Debug, Serialize)]
pub struct Value {
    pub bit: bool,
    pub int: i32,
}

#[derive(Clone, Copy, Default, Serialize)]
pub struct Flow {
    /// The contact conducts, or the output is driven.
    pub on: bool,
    /// Power reaches the right side.
    pub power: bool,
}

#[derive(Clone)]
pub struct Engine {
    pub program: Program,
    places: HashMap<String, Place>,
    pub values: HashMap<String, Value>,
    /// Power flow of the last scan, by contact, output and rung id.
    pub flow: HashMap<String, Flow>,
    before: HashMap<String, bool>,
    elapsed_us: HashMap<String, i64>,
}

/// One way to turn a rung on: every listed contact has to change.
pub type Missing = Vec<String>;

#[derive(Serialize)]
pub struct Why {
    pub rung: String,
    pub output: String,
    pub on: bool,
    pub ways: Vec<Missing>,
}

impl Engine {
    pub fn new(program: Program) -> Engine {
        let places: HashMap<_, _> = program.tags.iter().map(|t| (t.name.clone(), program.place(t).unwrap())).collect();
        let values = places.keys().map(|n| (n.clone(), Value::default())).collect();
        Engine { program, places, values, flow: HashMap::new(), before: HashMap::new(), elapsed_us: HashMap::new() }
    }

    pub fn scan(&mut self, inputs: &[u8], from_machine: &[u8], peer_ok: bool, dt_us: i64) {
        for (name, place) in &self.places {
            let value = self.values.get_mut(name).unwrap();
            match *place {
                Place::Input(o, b) => value.bit = inputs[o] >> b & 1 == 1,
                Place::FromBit(o, b) => value.bit = from_machine[o] >> b & 1 == 1,
                Place::FromInt(o) => value.int = i32::from_le_bytes(from_machine[o..o + 4].try_into().unwrap()),
                Place::PeerOk => value.bit = peer_ok,
                _ => {}
            }
        }
        let rungs = std::mem::take(&mut self.program.rungs);
        for rung in &rungs {
            let on = self.eval(&rung.when, true);
            self.flow.insert(rung.id.clone(), Flow { on, power: on });
            for output in &rung.then {
                self.drive(output, on, dt_us);
            }
        }
        self.program.rungs = rungs;
    }

    /// Every branch is evaluated, even without power, so edges and the display stay correct.
    fn eval(&mut self, node: &Node, power: bool) -> bool {
        match node {
            Node::All { all } => all.iter().fold(power, |p, n| self.eval(n, p)),
            Node::Any { any } => any.iter().fold(false, |p, n| self.eval(n, power) | p),
            Node::Contact(c) => {
                let on = match &c.test {
                    Test::No { tag } => self.values[tag].bit,
                    Test::Nc { tag } => !self.values[tag].bit,
                    Test::Rise { tag } | Test::Fall { tag } => {
                        let now = self.values[tag].bit;
                        // The first scan after a start never sees an edge.
                        let before = self.before.insert(c.id.clone(), now).unwrap_or(now);
                        now != before && now == matches!(c.test, Test::Rise { .. })
                    }
                    Test::Cmp { a, is, b } => {
                        let (a, b) = (self.number(a), self.number(b));
                        match is {
                            Cmp::Eq => a == b,
                            Cmp::Ne => a != b,
                            Cmp::Lt => a < b,
                            Cmp::Le => a <= b,
                            Cmp::Gt => a > b,
                            Cmp::Ge => a >= b,
                        }
                    }
                };
                self.flow.insert(c.id.clone(), Flow { on, power: on && power });
                on && power
            }
        }
    }

    fn number(&self, operand: &Operand) -> i32 {
        match operand {
            Operand::Value(v) => *v,
            Operand::Tag(t) => self.values[t].int,
        }
    }

    fn drive(&mut self, output: &Output, on: bool, dt_us: i64) {
        self.flow.insert(output.id.clone(), Flow { on, power: on });
        let before = self.before.insert(output.id.clone(), on).unwrap_or(on);
        let rising = on && !before;
        let moved = match &output.action {
            Action::Mov { from, .. } => self.number(from),
            _ => 0,
        };
        let value = self.values.get_mut(output.action.target()).unwrap();
        match &output.action {
            Action::Out { .. } => value.bit = on,
            Action::Set { .. } => value.bit |= on,
            Action::Rst { .. } if on => *value = Value::default(),
            Action::Rst { .. } => {}
            Action::Mov { .. } if on => value.int = moved,
            Action::Mov { .. } => {}
            Action::Ctu { preset, .. } => {
                value.int = value.int.saturating_add(rising as i32);
                value.bit = value.int >= preset.value;
            }
            Action::Ton { tag, preset } | Action::Tof { tag, preset } => {
                let off_delay = matches!(output.action, Action::Tof { .. });
                let elapsed = self.elapsed_us.entry(tag.clone()).or_default();
                let limit = preset.value as i64 * 1000;
                let running = if off_delay { !on && value.bit } else { on };
                *elapsed = if running { (*elapsed + dt_us).min(limit) } else { 0 };
                value.bit = if off_delay { on || (value.bit && *elapsed < limit) } else { on && *elapsed >= limit };
                value.int = (*elapsed / 1000) as i32;
            }
        }
    }

    /// Builds the output image. Unused bits are 0.
    pub fn outputs(&self, outputs: &mut [u8], to_machine: &mut [u8]) {
        for (name, place) in &self.places {
            let value = self.values[name];
            match *place {
                Place::Output(o, b) => outputs[o] |= (value.bit as u8) << b,
                Place::ToBit(o, b) => to_machine[o] |= (value.bit as u8) << b,
                Place::ToInt(o) => to_machine[o..o + 4].copy_from_slice(&value.int.to_le_bytes()),
                _ => {}
            }
        }
    }

    pub fn set_preset(&mut self, tag: &str, new: i32) -> Result<i32, String> {
        let preset = self.program.rungs.iter_mut().flat_map(|r| &mut r.then)
            .filter(|o| o.action.target() == tag).find_map(|o| o.action.preset_mut())
            .ok_or_else(|| format!("{tag} has no preset"))?;
        if new < preset.min || new > preset.max {
            return Err(format!("{tag}: {} to {} only", preset.min, preset.max));
        }
        Ok(std::mem::replace(&mut preset.value, new))
    }

    /// For each rung that can turn the tag on, which contacts are in the way?
    pub fn why(&self, tag: &str) -> Vec<Why> {
        let mut found = Vec::new();
        for rung in &self.program.rungs {
            for o in &rung.then {
                if o.action.target() == tag && !matches!(o.action, Action::Rst { .. } | Action::Mov { .. }) {
                    let mut ways = self.missing(&rung.when);
                    ways.sort_by_key(Vec::len);
                    let on = self.flow.get(&rung.id).is_some_and(|f| f.on);
                    found.push(Why { rung: rung.id.clone(), output: o.id.clone(), on, ways });
                }
            }
        }
        found
    }

    fn missing(&self, node: &Node) -> Vec<Missing> {
        const LIMIT: usize = 32;
        match node {
            Node::Contact(c) if self.flow.get(&c.id).is_some_and(|f| f.on) => vec![vec![]],
            Node::Contact(c) => vec![vec![c.id.clone()]],
            Node::Any { any } => {
                let ways: Vec<_> = any.iter().flat_map(|n| self.missing(n)).collect();
                // A branch that conducts needs nothing else.
                if ways.iter().any(Vec::is_empty) { vec![vec![]] } else { ways.into_iter().take(LIMIT).collect() }
            }
            Node::All { all } => all.iter().fold(vec![vec![]], |ways, n| {
                let more = self.missing(n);
                ways.iter().flat_map(|w| more.iter().map(move |m| [w.clone(), m.clone()].concat())).take(LIMIT).collect()
            }),
        }
    }
}
