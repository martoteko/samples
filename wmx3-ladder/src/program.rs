//! The ladder program: the JSON format, its checks, and the C++ header made from its tags.
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, HashSet};
use std::fmt::Write;

#[derive(Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Program {
    pub title: String,
    pub scan_ms: u64,
    pub peer_timeout_ms: u64,
    pub areas: Areas,
    pub tags: Vec<Tag>,
    pub rungs: Vec<Rung>,
}

/// The only addresses that the runtime touches.
/// The first 4 bytes of each user memory block hold an update number.
#[derive(Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Areas {
    pub inputs: Area,
    pub outputs: Area,
    pub to_machine: Area,
    pub from_machine: Area,
}

#[derive(Clone, Copy, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Area {
    pub at: usize,
    pub size: usize,
}

#[derive(Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Kind {
    /// A bit or a 32-bit integer at `addr`.
    Io,
    Relay,
    Timer,
    Counter,
    /// On while the machine application keeps updating its block.
    PeerOk,
}

#[derive(Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Tag {
    pub name: String,
    #[serde(default = "io")]
    pub kind: Kind,
    /// X0.0 input bit, Y0.0 output bit, M2052.0 user memory bit, MD2056 user memory integer.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub addr: Option<String>,
    #[serde(default)]
    pub comment: String,
}
fn io() -> Kind {
    Kind::Io
}

#[derive(Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Rung {
    pub id: String,
    #[serde(default)]
    pub comment: String,
    pub when: Node,
    pub then: Vec<Output>,
}

#[derive(Clone, Serialize, Deserialize)]
#[serde(untagged)]
pub enum Node {
    All { all: Vec<Node> },
    Any { any: Vec<Node> },
    Contact(Contact),
}

#[derive(Clone, Serialize, Deserialize)]
pub struct Contact {
    pub id: String,
    #[serde(flatten)]
    pub test: Test,
}

#[derive(Clone, Serialize, Deserialize)]
#[serde(tag = "op", rename_all = "snake_case")]
pub enum Test {
    /// Normally open, normally closed, rising edge, falling edge.
    No { tag: String },
    Nc { tag: String },
    Rise { tag: String },
    Fall { tag: String },
    Cmp { a: Operand, is: Cmp, b: Operand },
}

#[derive(Clone, Copy, Serialize, Deserialize)]
pub enum Cmp {
    #[serde(rename = "==")]
    Eq,
    #[serde(rename = "!=")]
    Ne,
    #[serde(rename = "<")]
    Lt,
    #[serde(rename = "<=")]
    Le,
    #[serde(rename = ">")]
    Gt,
    #[serde(rename = ">=")]
    Ge,
}

#[derive(Clone, Serialize, Deserialize)]
#[serde(untagged)]
pub enum Operand {
    Value(i32),
    Tag(String),
}

#[derive(Clone, Serialize, Deserialize)]
pub struct Output {
    pub id: String,
    #[serde(flatten)]
    pub action: Action,
}

#[derive(Clone, Serialize, Deserialize)]
#[serde(tag = "op", rename_all = "snake_case")]
pub enum Action {
    Out { tag: String },
    Set { tag: String },
    Rst { tag: String },
    /// On-delay and off-delay timers, in milliseconds.
    Ton { tag: String, preset: Preset },
    Tof { tag: String, preset: Preset },
    /// Counts rising edges of the rung.
    Ctu { tag: String, preset: Preset },
    Mov { from: Operand, to: String },
}

#[derive(Clone, Copy, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Preset {
    pub value: i32,
    /// The range that the monitor screen accepts.
    pub min: i32,
    pub max: i32,
}

impl Action {
    pub fn target(&self) -> &str {
        match self {
            Action::Out { tag } | Action::Set { tag } | Action::Rst { tag } => tag,
            Action::Ton { tag, .. } | Action::Tof { tag, .. } | Action::Ctu { tag, .. } => tag,
            Action::Mov { to, .. } => to,
        }
    }
    pub fn preset_mut(&mut self) -> Option<&mut Preset> {
        match self {
            Action::Ton { preset, .. } | Action::Tof { preset, .. } | Action::Ctu { preset, .. } => Some(preset),
            _ => None,
        }
    }
}

/// Where the value of a tag lives. Offsets are relative to the area.
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Place {
    Input(usize, u8),
    Output(usize, u8),
    ToBit(usize, u8),
    ToInt(usize),
    FromBit(usize, u8),
    FromInt(usize),
    Relay,
    Timer,
    Counter,
    PeerOk,
}

impl Place {
    pub fn is_bit(self) -> bool {
        !matches!(self, Place::ToInt(_) | Place::FromInt(_))
    }
    fn is_number(self) -> bool {
        !self.is_bit() || matches!(self, Place::Timer | Place::Counter)
    }
}

impl Node {
    pub fn contacts<'a>(&'a self, out: &mut Vec<&'a Contact>) {
        match self {
            Node::All { all: nodes } | Node::Any { any: nodes } => nodes.iter().for_each(|n| n.contacts(out)),
            Node::Contact(c) => out.push(c),
        }
    }
}

impl Program {
    pub fn parse(text: &str) -> Result<Program, Vec<String>> {
        let program: Program = serde_json::from_str(text).map_err(|e| vec![e.to_string()])?;
        program.check()?;
        Ok(program)
    }

    pub fn place(&self, tag: &Tag) -> Result<Place, String> {
        let fail = |why: &str| Err(format!("tag {}: {why}", tag.name));
        match (tag.kind, &tag.addr) {
            (Kind::Relay, None) => return Ok(Place::Relay),
            (Kind::Timer, None) => return Ok(Place::Timer),
            (Kind::Counter, None) => return Ok(Place::Counter),
            (Kind::PeerOk, None) => return Ok(Place::PeerOk),
            (Kind::Io, Some(_)) => {}
            _ => return fail("only io tags have an addr, and they need one"),
        }
        let addr = tag.addr.as_deref().unwrap();
        let within = |area: Area, at: usize, size: usize, reserved: usize| {
            (at >= area.at + reserved && at + size <= area.at + area.size).then(|| at - area.at)
        };
        if let Some(at) = addr.strip_prefix("MD").and_then(|a| a.parse::<usize>().ok()) {
            if at % 4 != 0 {
                return fail("integers must be at a multiple of 4");
            }
            if let Some(o) = within(self.areas.to_machine, at, 4, 4) {
                return Ok(Place::ToInt(o));
            }
            if let Some(o) = within(self.areas.from_machine, at, 4, 4) {
                return Ok(Place::FromInt(o));
            }
            return fail("outside the areas of the ladder");
        }
        let parsed = addr.get(1..).and_then(|a| a.split_once('.'))
            .and_then(|(byte, bit)| Some((byte.parse::<usize>().ok()?, bit.parse::<u8>().ok()?)));
        let Some((byte, bit)) = parsed.filter(|p| p.1 < 8) else {
            return fail("bad address");
        };
        let place = match &addr[..1] {
            "X" => within(self.areas.inputs, byte, 1, 0).map(|o| Place::Input(o, bit)),
            "Y" => within(self.areas.outputs, byte, 1, 0).map(|o| Place::Output(o, bit)),
            "M" => within(self.areas.to_machine, byte, 1, 4).map(|o| Place::ToBit(o, bit))
                .or_else(|| within(self.areas.from_machine, byte, 1, 4).map(|o| Place::FromBit(o, bit))),
            _ => return fail("bad address"),
        };
        place.ok_or_else(|| format!("tag {}: outside the areas of the ladder", tag.name))
    }

    fn check(&self) -> Result<(), Vec<String>> {
        let mut errors = Vec::new();
        if !(1..=1000).contains(&self.scan_ms) {
            errors.push("scan_ms must be from 1 to 1000".into());
        }
        if self.peer_timeout_ms < self.scan_ms * 2 {
            errors.push("peer_timeout_ms must be at least two scans".into());
        }
        let (to, from) = (self.areas.to_machine, self.areas.from_machine);
        for (name, a, block) in [("inputs", self.areas.inputs, false), ("outputs", self.areas.outputs, false),
                                 ("to_machine", to, true), ("from_machine", from, true)] {
            let limit = if block { 2_539_520 } else { 8000 };
            if a.size == 0 || a.size > 4096 || a.at > limit || a.at + a.size > limit || (block && (a.at % 4 != 0 || a.size < 8)) {
                errors.push(format!("area {name}: bad position or size"));
            }
        }
        if !errors.is_empty() {
            return Err(errors);
        }
        if to.at < from.at + from.size && from.at < to.at + to.size {
            errors.push("the two user memory blocks overlap".into());
        }

        let mut places = HashMap::new();
        let mut used: HashMap<(u8, usize, u8), &str> = HashMap::new();
        for tag in &self.tags {
            let c_name = tag.name.starts_with(|c: char| c.is_ascii_uppercase())
                && tag.name.chars().all(|c| c.is_ascii_uppercase() || c.is_ascii_digit() || c == '_');
            if !c_name {
                errors.push(format!("tag {}: use A-Z, 0-9 and _", tag.name));
            }
            let place = match self.place(tag) {
                Ok(place) => place,
                Err(e) => {
                    errors.push(e);
                    continue;
                }
            };
            let bits: Vec<(u8, usize, u8)> = match place {
                Place::Input(o, b) => vec![(0, o, b)],
                Place::Output(o, b) => vec![(1, o, b)],
                Place::ToBit(o, b) => vec![(2, o, b)],
                Place::FromBit(o, b) => vec![(3, o, b)],
                Place::ToInt(o) => (0..32).map(|i| (2, o + i / 8, (i % 8) as u8)).collect(),
                Place::FromInt(o) => (0..32).map(|i| (3, o + i / 8, (i % 8) as u8)).collect(),
                _ => vec![],
            };
            if let Some(other) = bits.iter().find_map(|b| used.insert(*b, &tag.name)) {
                errors.push(format!("tag {}: overlaps {other}", tag.name));
            }
            if places.insert(tag.name.as_str(), place).is_some() {
                errors.push(format!("tag {}: defined twice", tag.name));
            }
        }

        let mut ids = HashSet::new();
        let mut coils: HashMap<&str, &str> = HashMap::new(); // tag -> how it is driven
        for rung in &self.rungs {
            let here = |text: String| format!("rung {}: {text}", rung.id);
            let mut contacts = Vec::new();
            rung.when.contacts(&mut contacts);
            for id in std::iter::once(&rung.id).chain(contacts.iter().map(|c| &c.id)).chain(rung.then.iter().map(|o| &o.id)) {
                if !ids.insert(id) {
                    errors.push(here(format!("id {id} is used twice")));
                }
            }
            if rung.then.is_empty() {
                errors.push(here("no output".into()));
            }
            if has_empty_any(&rung.when) {
                errors.push(here("an empty any is never on".into()));
            }
            let mut want = |name: &str, ok: fn(Place) -> bool, what: &str| match places.get(name) {
                None => errors.push(here(format!("unknown tag {name}"))),
                Some(p) if !ok(*p) => errors.push(here(format!("{name} is not {what}"))),
                _ => {}
            };
            for c in contacts {
                match &c.test {
                    Test::No { tag } | Test::Nc { tag } | Test::Rise { tag } | Test::Fall { tag } => {
                        want(tag, Place::is_bit, "a bit")
                    }
                    Test::Cmp { a, b, .. } => {
                        for operand in [a, b] {
                            if let Operand::Tag(t) = operand {
                                want(t, Place::is_number, "a number");
                            }
                        }
                    }
                }
            }
            for o in &rung.then {
                let bit = |p| matches!(p, Place::Output(..) | Place::ToBit(..) | Place::Relay);
                let resettable = |p| matches!(p, Place::Output(..) | Place::ToBit(..) | Place::Relay | Place::Counter);
                let target = o.action.target();
                match &o.action {
                    Action::Out { .. } | Action::Set { .. } => want(target, bit, "a bit that the ladder may write"),
                    Action::Rst { .. } => want(target, resettable, "a bit or counter that the ladder may write"),
                    Action::Ton { .. } | Action::Tof { .. } => want(target, |p| p == Place::Timer, "a timer"),
                    Action::Ctu { .. } => want(target, |p| p == Place::Counter, "a counter"),
                    Action::Mov { from, .. } => {
                        want(target, |p| matches!(p, Place::ToInt(_)), "an integer that the ladder may write");
                        if let Operand::Tag(t) = from {
                            want(t, Place::is_number, "a number");
                        }
                    }
                }
            }
            for o in &rung.then {
                let target = o.action.target();
                let how = match &o.action {
                    Action::Set { .. } | Action::Rst { .. } => "set/rst",
                    Action::Mov { .. } => "mov",
                    _ => "coil",
                };
                // A counter is counted by one coil and cleared by any number of rst.
                let counter_reset = how == "set/rst" && places.get(target) == Some(&Place::Counter);
                if !counter_reset {
                    if let Some(before) = coils.insert(target, how) {
                        if how == "coil" || before == "coil" {
                            errors.push(here(format!("{target} is already driven by another rung")));
                        }
                    }
                }
                if let Some(p) = o.action.clone().preset_mut() {
                    if p.min < 0 || p.min > p.value || p.value > p.max {
                        errors.push(here(format!("{target}: preset must satisfy 0 <= min <= value <= max")));
                    }
                }
            }
        }
        if errors.is_empty() { Ok(()) } else { Err(errors) }
    }

    /// The same addresses for the C++ side.
    pub fn header(&self) -> String {
        let mut h = String::from(
            "// Generated from the ladder program by `wmx3-ladder header`. Do not edit.\n#pragma once\n\nnamespace tags {\n\
             struct Block { unsigned at, size; };\nstruct Bit { unsigned offset, bit; };\nstruct Int { unsigned offset; };\n\n\
             // Offsets are from the start of the block. Bytes 0 to 3 are the update number.\n");
        for (name, area, to) in [("to_machine", self.areas.to_machine, true), ("from_machine", self.areas.from_machine, false)] {
            let _ = writeln!(h, "namespace {name} {{\nconstexpr Block block{{{}, {}}};", area.at, area.size);
            for tag in &self.tags {
                let line = match self.place(tag) {
                    Ok(Place::ToBit(o, b)) if to => format!("Bit {}{{{o}, {b}}}", tag.name),
                    Ok(Place::FromBit(o, b)) if !to => format!("Bit {}{{{o}, {b}}}", tag.name),
                    Ok(Place::ToInt(o)) if to => format!("Int {}{{{o}}}", tag.name),
                    Ok(Place::FromInt(o)) if !to => format!("Int {}{{{o}}}", tag.name),
                    _ => continue,
                };
                let _ = writeln!(h, "constexpr {line};");
            }
            let _ = writeln!(h, "}}  // namespace {name}\n");
        }
        h + "}  // namespace tags\n"
    }
}

fn has_empty_any(node: &Node) -> bool {
    match node {
        Node::Any { any } => any.is_empty() || any.iter().any(has_empty_any),
        Node::All { all } => all.iter().any(has_empty_any),
        Node::Contact(_) => false,
    }
}
