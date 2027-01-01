use crate::engine::{Engine, Value};
use crate::mock::Mock;
use crate::program::Program;
use crate::runtime::{Runtime, State};
use serde_json::{json, Value as Json};
use std::time::Duration;

const PROGRAM: &str = include_str!("../programs/clamp-transfer.json");
const SIM: &str = include_str!("../programs/clamp-transfer.sim.json");

fn small(tags: Json, rungs: Json) -> Result<Program, Vec<String>> {
    let areas = json!({"inputs": {"at": 0, "size": 1}, "outputs": {"at": 0, "size": 1},
                       "to_machine": {"at": 64, "size": 16}, "from_machine": {"at": 128, "size": 16}});
    Program::parse(&json!({"title": "", "scan_ms": 10, "peer_timeout_ms": 100, "areas": areas, "tags": tags, "rungs": rungs}).to_string())
}
fn tags() -> Json {
    json!([{"name": "A", "addr": "X0.0"}, {"name": "B", "addr": "X0.1"}, {"name": "Q", "addr": "Y0.0"},
           {"name": "T", "kind": "timer"}, {"name": "C", "kind": "counter"}, {"name": "N", "addr": "MD132"}, {"name": "W", "addr": "MD68"}])
}
fn step(engine: &mut Engine, inputs: u8) {
    engine.scan(&[inputs], &[0; 16], true, 10_000);
}
fn errors(rungs: Json) -> String {
    small(tags(), rungs).err().expect("should be refused").join("; ")
}

#[test]
fn self_hold_and_power_flow() {
    let p = small(tags(), json!([{"id": "r", "when": {"all": [
        {"any": [{"id": "a", "op": "no", "tag": "A"}, {"id": "h", "op": "no", "tag": "Q"}]},
        {"id": "b", "op": "nc", "tag": "B"}]}, "then": [{"id": "q", "op": "out", "tag": "Q"}]}])).unwrap();
    let mut e = Engine::new(p);
    for (input, q) in [(0, false), (1, true), (0, true), (2, false), (0, false)] {
        step(&mut e, input);
        assert_eq!(e.values["Q"].bit, q);
    }
    assert!(e.flow["b"].on && !e.flow["b"].power);
    let why = e.why("Q");
    assert_eq!(why[0].ways, [["a"], ["h"]]);
    step(&mut e, 2);
    assert_eq!(e.why("Q")[0].ways, [["a", "b"], ["h", "b"]]);
}

#[test]
fn timers_counters_and_edges() {
    let preset = json!({"value": 30, "min": 0, "max": 100});
    let p = small(tags(), json!([
        {"id": "r1", "when": {"id": "a", "op": "no", "tag": "A"}, "then": [{"id": "t", "op": "ton", "tag": "T", "preset": preset}]},
        {"id": "r2", "when": {"id": "b", "op": "no", "tag": "B"}, "then": [{"id": "c", "op": "ctu", "tag": "C", "preset": {"value": 2, "min": 1, "max": 9}}]},
        {"id": "r3", "when": {"id": "e", "op": "rise", "tag": "A"}, "then": [{"id": "q", "op": "out", "tag": "Q"}]}])).unwrap();
    let mut e = Engine::new(p);
    // Inputs that are already on at the start are not edges.
    step(&mut e, 3);
    assert_eq!((e.values["C"], e.values["Q"].bit), (Value::default(), false));
    step(&mut e, 0);
    step(&mut e, 1);
    assert!(e.values["Q"].bit);
    step(&mut e, 1);
    assert!(!e.values["Q"].bit && !e.values["T"].bit);
    step(&mut e, 1);
    assert_eq!(e.values["T"], Value { bit: true, int: 30 });
    step(&mut e, 2);
    assert_eq!(e.values["T"], Value::default());
    step(&mut e, 2);
    step(&mut e, 0);
    step(&mut e, 2);
    assert_eq!(e.values["C"], Value { bit: true, int: 2 });
    assert!(e.set_preset("T", 101).is_err() && e.set_preset("T", 100) == Ok(30));
}

#[test]
fn off_delay() {
    let p = small(tags(), json!([{"id": "r", "when": {"id": "a", "op": "no", "tag": "A"},
        "then": [{"id": "t", "op": "tof", "tag": "T", "preset": {"value": 20, "min": 0, "max": 100}}]}])).unwrap();
    let mut e = Engine::new(p);
    let seen: Vec<bool> = [0, 1, 0, 0, 0].iter().map(|i| { step(&mut e, *i); e.values["T"].bit }).collect();
    assert_eq!(seen, [false, true, true, false, false]);
}

#[test]
fn refuses_bad_programs() {
    let on = json!({"id": "a", "op": "no", "tag": "A"});
    assert!(errors(json!([{"id": "r", "when": on, "then": [{"id": "x", "op": "out", "tag": "B"}]}])).contains("may write"));
    assert!(errors(json!([{"id": "r", "when": on, "then": [{"id": "x", "op": "mov", "from": 1, "to": "N"}]}])).contains("may write"));
    assert!(errors(json!([{"id": "r", "when": on, "then": [{"id": "x", "op": "out", "tag": "Q"}, {"id": "y", "op": "set", "tag": "Q"}]}])).contains("already driven"));
    assert!(errors(json!([{"id": "r", "when": on, "then": [{"id": "x", "op": "out", "tag": "NOPE"}]}])).contains("unknown tag"));
    for (addr, text) in [("Y1.0", "outside"), ("M64.0", "outside"), ("MD76", ""), ("MD80", "outside"), ("MD70", "multiple"), ("X0.8", "bad"), ("Xé", "bad")] {
        let result = small(json!([{"name": "Z", "addr": addr}]), json!([]));
        assert_eq!(result.is_ok(), text.is_empty(), "{addr}");
        assert!(text.is_empty() || result.err().unwrap()[0].contains(text), "{addr}");
    }
    assert!(small(json!([{"name": "Z", "addr": "M69.3"}, {"name": "Y", "addr": "MD68"}]), json!([])).err().unwrap()[0].contains("overlaps"));
}

fn machine() -> Runtime<Mock> {
    Runtime::new(Program::parse(PROGRAM).unwrap(), Mock::new(), Some(serde_json::from_str(SIM).unwrap())).unwrap()
}
fn run(r: &mut Runtime<Mock>, ms: u64) {
    (0..ms / 10).for_each(|_| r.tick(Duration::from_millis(10)));
}
fn press(r: &mut Runtime<Mock>, tag: &str) {
    r.set_virtual_input(tag, Some(true)).unwrap();
    run(r, 50);
    r.set_virtual_input(tag, Some(false)).unwrap();
    run(r, 50);
}
fn on(r: &Runtime<Mock>, tag: &str) -> bool {
    r.engine.values[tag].bit
}

#[test]
fn makes_one_part_and_writes_only_its_block() {
    let mut r = machine();
    run(&mut r, 100);
    press(&mut r, "START");
    r.set_virtual_input("PART", Some(true)).unwrap();
    run(&mut r, 1000);
    assert!(on(&r, "STEP_GO") && on(&r, "CLAMP"));
    run(&mut r, 3000);
    assert!(on(&r, "STEP_REMOVE") && !on(&r, "CLAMP") && r.backend.position == 0.0);
    assert_eq!(r.engine.values["COUNT"].int, 1);
    assert!(r.backend.written.iter().all(|(at, size)| *at >= 2048 && at + size <= 2064));
}

#[test]
fn stop_keeps_the_step_and_resumes() {
    let mut r = machine();
    run(&mut r, 100);
    r.set_virtual_input("PART", Some(true)).unwrap();
    press(&mut r, "START");
    run(&mut r, 1000);
    r.set_virtual_input("STOP_OK", Some(false)).unwrap();
    run(&mut r, 50);
    let stopped = r.backend.position;
    assert!(stopped > 0.0 && stopped < 1000.0);
    r.set_virtual_input("STOP_OK", Some(true)).unwrap();
    run(&mut r, 500);
    assert!(r.backend.position == stopped && on(&r, "CLAMP"));
    press(&mut r, "START");
    run(&mut r, 3000);
    assert_eq!(r.engine.values["COUNT"].int, 1);
}

#[test]
fn clamp_sensor_failure_is_explained() {
    let mut r = machine();
    run(&mut r, 100);
    r.set_virtual_input("CLAMPED", Some(false)).unwrap();
    r.set_virtual_input("PART", Some(true)).unwrap();
    press(&mut r, "START");
    run(&mut r, 1500);
    // The settle timer waits for exactly one contact: CLAMPED.
    let why = r.engine.why("T_SETTLE");
    assert_eq!(why[0].ways.len(), 1);
    assert_eq!(why[0].ways[0].len(), 1);
    run(&mut r, 1000);
    assert!(on(&r, "ALARM") && !on(&r, "RUN"));
}

#[test]
fn silent_machine_and_lost_link() {
    let mut r = machine();
    run(&mut r, 100);
    press(&mut r, "START");
    assert!(on(&r, "RUN"));
    r.backend.machine_alive = false;
    run(&mut r, 300);
    assert!(!on(&r, "PEER_OK") && !on(&r, "RUN"));

    r.backend.connected = false;
    run(&mut r, 20);
    r.backend.connected = true;
    run(&mut r, 100);
    assert!(matches!(r.state, State::Fault(_)), "a fault stays until a restart");
    r.restart();
    r.backend.machine_alive = true;
    run(&mut r, 100);
    assert!(r.state == State::Running && !on(&r, "RUN"));
}

#[test]
fn header_is_up_to_date() {
    let header = include_str!("../machine/tags.hpp").replace("\r\n", "\n");
    assert_eq!(Program::parse(PROGRAM).unwrap().header(), header);
}
