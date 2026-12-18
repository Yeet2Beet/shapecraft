//! The control channel: JSON lines on a local TCP port, so scripts, tests and the MCP bridge can drive
//! the running app.
//!
//! Request: `{"id": 1, "method": "engine.execute", "params": {"command": "rectangle", "params": {...}}}`
//! Reply:   `{"id": 1, "result": ...}` or `{"id": 1, "error": "..."}`

use std::io::{BufRead, BufReader, Write};
use std::net::{TcpListener, TcpStream};
use std::sync::mpsc::{self, Receiver, Sender};
use std::thread;

use serde_json::{Value, json};

pub struct Request {
    pub method: String,
    pub params: Value,
    pub reply: Sender<Result<Value, String>>,
}

pub struct Server {
    pub port: u16,
    pub requests: Receiver<Request>,
}

const MAX_LINE: usize = 4 * 1024 * 1024;

impl Server {
    /// Listens on 127.0.0.1 only. `wake` is called after each request so the UI picks it up promptly.
    pub fn start(port: u16, wake: impl Fn() + Send + Sync + Clone + 'static) -> std::io::Result<Server> {
        let listener = TcpListener::bind(("127.0.0.1", port))?;
        let port = listener.local_addr()?.port();
        let (tx, rx) = mpsc::channel();
        thread::Builder::new().name("control-accept".into()).spawn(move || {
            for stream in listener.incoming().flatten() {
                let tx = tx.clone();
                let wake = wake.clone();
                let _ = thread::Builder::new().name("control-conn".into()).spawn(move || serve(stream, tx, wake));
            }
        })?;
        Ok(Server { port, requests: rx })
    }
}

fn serve(stream: TcpStream, tx: Sender<Request>, wake: impl Fn()) {
    let Ok(mut out) = stream.try_clone() else { return };
    let reader = BufReader::new(stream);
    for line in reader.lines() {
        let Ok(line) = line else { return };
        if line.len() > MAX_LINE {
            let _ = writeln!(out, "{}", json!({ "id": null, "error": "request too large" }));
            continue;
        }
        let line = line.trim();
        if line.is_empty() {
            continue;
        }
        let reply = match serde_json::from_str::<Value>(line) {
            Ok(req) => {
                let id = req.get("id").cloned().unwrap_or(Value::Null);
                let method = req.get("method").and_then(Value::as_str).unwrap_or("").to_string();
                let params = req.get("params").cloned().unwrap_or(Value::Null);
                let (rtx, rrx) = mpsc::channel();
                if tx.send(Request { method, params, reply: rtx }).is_err() {
                    return;
                }
                wake();
                match rrx.recv() {
                    Ok(Ok(result)) => json!({ "id": id, "result": result }),
                    Ok(Err(e)) => json!({ "id": id, "error": e }),
                    Err(_) => json!({ "id": id, "error": "the app closed" }),
                }
            }
            // Anything else ends the connection. A web page can't open a raw socket, but it can POST to 127.0.0.1:
            // its request line and headers come first and aren't JSON, so the connection closes before the body
            // (which a page controls) is read. Without this, any site open in a browser could drive the app.
            Err(e) => {
                let _ = writeln!(out, "{}", json!({ "id": null, "error": format!("bad JSON: {e}") }));
                return;
            }
        };
        if writeln!(out, "{reply}").is_err() {
            return;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Read;
    use std::time::Duration;

    /// Serves one connection on a free port; requests are answered with their method.
    fn serve_one() -> u16 {
        let listener = TcpListener::bind(("127.0.0.1", 0)).unwrap();
        let port = listener.local_addr().unwrap().port();
        let (tx, rx) = mpsc::channel::<Request>();
        thread::spawn(move || {
            for r in rx {
                let _ = r.reply.send(Ok(Value::String(r.method)));
            }
        });
        thread::spawn(move || {
            if let Some(Ok(stream)) = listener.incoming().next() {
                serve(stream, tx, || {});
            }
        });
        port
    }

    #[test]
    fn json_lines_are_answered() {
        let port = serve_one();
        let mut s = TcpStream::connect(("127.0.0.1", port)).unwrap();
        s.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
        writeln!(s, r#"{{"id":1,"method":"ui.state"}}"#).unwrap();
        writeln!(s, r#"{{"id":2,"method":"engine.commands"}}"#).unwrap();
        let mut lines = BufReader::new(s).lines();
        assert!(lines.next().unwrap().unwrap().contains("ui.state"));
        assert!(lines.next().unwrap().unwrap().contains("engine.commands"));
    }

    /// A browser's cross-site POST (fetch with mode "no-cors", text/plain) carries a JSON line in its body. Its
    /// request line isn't JSON, so the connection ends there and the body is never run.
    #[test]
    fn a_web_page_post_runs_nothing() {
        let port = serve_one();
        let mut s = TcpStream::connect(("127.0.0.1", port)).unwrap();
        s.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
        let body = r#"{"id":1,"method":"project.delete","params":{"path":"x"}}"#;
        let req = format!(
            "POST / HTTP/1.1\r\nHost: 127.0.0.1:{port}\r\nContent-Type: text/plain\r\nOrigin: https://evil.example\r\nContent-Length: {}\r\n\r\n{body}\n",
            body.len()
        );
        let _ = s.write_all(req.as_bytes());
        let mut answer = String::new();
        let _ = s.read_to_string(&mut answer);
        assert!(answer.contains("bad JSON"), "{answer}");
        assert!(!answer.contains("project.delete"), "{answer}");
    }
}
