//! The monitor: one page and a small JSON API, for this PC only.
use crate::runtime::{Backend, Runtime};
use serde_json::{json, Value};
use std::io::Read;
use std::sync::{Arc, Mutex};
use tiny_http::{Header, Method, Request, Response, Server};

const PAGE: &str = include_str!("../ui/index.html");

pub fn serve<B: Backend>(server: Server, port: u16, runtime: Arc<Mutex<Runtime<B>>>) {
    for mut request in server.incoming_requests() {
        let (status, kind, body) = if !allowed(&request, port) {
            (403, "text/plain", "Forbidden".into())
        } else if request.url() == "/" {
            (200, "text/html; charset=utf-8", PAGE.to_string())
        } else {
            match answer(&mut request, &runtime) {
                Ok(value) => (200, "application/json", value.to_string()),
                Err(e) => (400, "application/json", json!({ "error": e }).to_string()),
            }
        };
        let response = Response::from_string(body).with_status_code(status)
            .with_header(Header::from_bytes("Content-Type", kind).unwrap())
            .with_header(Header::from_bytes("Cache-Control", "no-store").unwrap());
        let _ = request.respond(response);
    }
}

/// Other web sites must not be able to operate the ladder through the browser.
fn allowed(request: &Request, port: u16) -> bool {
    let header = |name: &'static str| {
        request.headers().iter().find(|h| h.field.equiv(name)).map(|h| h.value.as_str().to_string())
    };
    let hosts = [format!("127.0.0.1:{port}"), format!("localhost:{port}")];
    header("Host").is_some_and(|h| hosts.contains(&h))
        && (*request.method() == Method::Get || header("X-Ladder").is_some())
}

fn answer<B: Backend>(request: &mut Request, runtime: &Mutex<Runtime<B>>) -> Result<Value, String> {
    let url = request.url().to_string();
    let to_json = |v: serde_json::Result<Value>| v.map_err(|e| e.to_string());
    if *request.method() == Method::Get {
        // Copy under the lock, and convert after releasing it, so that the scan waits as little as possible.
        return match url.split_once("?tag=").unwrap_or((&url, "")) {
            ("/api/state", _) => {
                let snapshot = runtime.lock().unwrap().snapshot();
                to_json(serde_json::to_value(snapshot))
            }
            ("/api/program", _) => {
                let program = runtime.lock().unwrap().engine.program.clone();
                to_json(serde_json::to_value(program))
            }
            ("/api/why", tag) => {
                let engine = runtime.lock().unwrap().engine.clone();
                to_json(serde_json::to_value(engine.why(tag)))
            }
            _ => Err("not found".into()),
        };
    }
    let mut text = String::new();
    request.as_reader().take(4096).read_to_string(&mut text).map_err(|e| e.to_string())?;
    let body: Value = serde_json::from_str(&text).map_err(|e| e.to_string())?;
    let tag = body["tag"].as_str().unwrap_or("");
    match url.as_str() {
        "/api/preset" => {
            let value = body["value"].as_i64().and_then(|v| i32::try_from(v).ok()).ok_or("value must be an integer")?;
            let old = runtime.lock().unwrap().engine.set_preset(tag, value)?;
            println!("Preset {tag}: {old} -> {value}");
        }
        "/api/input" => {
            let on = match &body["on"] {
                Value::Bool(on) => Some(*on),
                Value::Null => None,
                _ => return Err("on must be true, false or null".into()),
            };
            runtime.lock().unwrap().set_virtual_input(tag, on)?;
        }
        "/api/restart" => runtime.lock().unwrap().restart(),
        _ => return Err("not found".into()),
    }
    Ok(json!({}))
}
