mod engine;
mod mock;
mod program;
mod runtime;
#[cfg(test)]
mod tests;
mod web;
#[cfg(feature = "wmx3")]
mod wmx;

use program::Program;
use runtime::{Backend, Runtime, Sim, State};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

const USAGE: &str = "Usage:
  wmx3-ladder check  <program.json>
  wmx3-ladder header <program.json>                    print the C++ header
  wmx3-ladder run    <program.json> [--sim <sim.json>] [--mock] [--port 8123]
The WMX3 directory comes from WMX3_ROOT.";

fn main() {
    if let Err(e) = start() {
        eprintln!("{e}");
        std::process::exit(1);
    }
}

fn start() -> Result<(), String> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let [command, path, options @ ..] = args.as_slice() else { return Err(USAGE.into()) };
    let text = std::fs::read_to_string(path).map_err(|e| format!("{path}: {e}"))?;
    let program = Program::parse(&text).map_err(|errors| format!("{path}:\n  {}", errors.join("\n  ")))?;
    match (command.as_str(), options) {
        ("check", []) => println!("{path}: OK, {} rungs, {} tags", program.rungs.len(), program.tags.len()),
        ("header", []) => print!("{}", program.header()),
        ("run", options) => return run(program, options),
        _ => return Err(USAGE.into()),
    }
    Ok(())
}

fn run(program: Program, options: &[String]) -> Result<(), String> {
    let (mut sim, mut use_mock, mut port) = (None, false, 8123);
    let mut options = options.iter();
    while let Some(option) = options.next() {
        match option.as_str() {
            "--mock" => use_mock = true,
            "--sim" => {
                let path = options.next().ok_or(USAGE)?;
                let text = std::fs::read_to_string(path).map_err(|e| format!("{path}: {e}"))?;
                sim = Some(serde_json::from_str::<Sim>(&text).map_err(|e| format!("{path}: {e}"))?);
            }
            "--port" => port = options.next().and_then(|p| p.parse().ok()).ok_or(USAGE)?,
            _ => return Err(USAGE.into()),
        }
    }
    if use_mock {
        return serve(Runtime::new(program, mock::Mock::new(), sim)?, port);
    }
    #[cfg(feature = "wmx3")]
    {
        let sdk = std::env::var("WMX3_ROOT").unwrap_or_else(|_| {
            if cfg!(windows) { r"C:\Program Files\SoftServo\WMX3_37u0".into() } else { "/opt/wmx3".into() }
        });
        serve(Runtime::new(program, wmx::Wmx::open(&sdk)?, sim)?, port)
    }
    #[cfg(not(feature = "wmx3"))]
    Err("Built without WMX3. Use --mock, or build with --features wmx3.".into())
}

fn serve<B: Backend + 'static>(runtime: Runtime<B>, port: u16) -> Result<(), String> {
    let server = tiny_http::Server::http(("127.0.0.1", port)).map_err(|e| format!("port {port}: {e}"))?;
    let period = Duration::from_millis(runtime.engine.program.scan_ms);
    let shared = Arc::new(Mutex::new(runtime));
    let web = shared.clone();
    std::thread::spawn(move || web::serve(server, port, web));
    println!("Monitor: http://127.0.0.1:{port}/");

    let mut last = Instant::now();
    let mut next = last + period;
    let mut shown = None;
    // Leaving the loop closes the device. Outputs keep their values, and the machine notices the silence.
    let quit = Arc::new(AtomicBool::new(false));
    let signal = quit.clone();
    ctrlc::set_handler(move || signal.store(true, Ordering::Relaxed)).map_err(|e| e.to_string())?;
    while !quit.load(Ordering::Relaxed) {
        std::thread::sleep(next.saturating_duration_since(Instant::now()));
        let now = Instant::now();
        // A panic in the ladder must end the process, so that the machine notices.
        let mut runtime = shared.lock().expect("the web thread panicked");
        runtime.tick(now - last);
        let state: State = runtime.state.clone();
        drop(runtime);
        if shown.as_ref() != Some(&state) {
            println!("{state:?}");
            shown = Some(state);
        }
        last = now;
        // Skip missed scans instead of catching up in a burst.
        next = (next + period).max(Instant::now());
    }
    shared.lock().unwrap().backend.close();
    Ok(())
}
