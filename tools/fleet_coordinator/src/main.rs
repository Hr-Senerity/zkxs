mod geometry;
mod grid;
mod state;

use bytes::Bytes;
use http_body_util::{BodyExt, Full, Limited};
use hyper::{
    body::Incoming, header, server::conn::http1, service::service_fn, Method, Request, Response,
    StatusCode,
};
use hyper_util::rt::TokioIo;
use mdns_sd::{ServiceDaemon, ServiceInfo};
use rustls::pki_types::{pem::PemObject, CertificateDer, PrivateKeyDer};
use serde::Deserialize;
use serde_json::{json, Value};
use state::{hash, Error, State};
use std::{
    convert::Infallible,
    fs::{self, File},
    io::{BufRead, Read, Write},
    net::{Ipv4Addr, SocketAddr},
    path::{Path, PathBuf},
    sync::{Arc, Mutex},
    time::Duration,
};
use subtle::ConstantTimeEq;
use tokio::{
    io::{AsyncRead, AsyncWrite},
    net::TcpListener,
    sync::Semaphore,
};
use tokio_rustls::TlsAcceptor;

#[derive(Deserialize)]
struct Config {
    listen: SocketAddr,
    state_dir: PathBuf,
    fleet_session_id: String,
    reader_token: String,
    writer_token: String,
    tls_cert_pem: Option<PathBuf>,
    tls_key_pem: Option<PathBuf>,
    #[serde(default)]
    auto_register: bool,
    advertise_mdns: Option<String>,
}
struct Authority {
    dir: PathBuf,
    state: State,
    reader_hash: String,
    revision_limit: u64,
    auto_register: bool,
    _lock: File,
}
// Reserve revisions by blocks. A restart always skips potentially observed live
// revisions without writing the durable ledger on every telemetry heartbeat.
fn reserve(dir: &Path, after: u64) -> std::io::Result<u64> {
    let limit = after
        .checked_add(1_000_000)
        .ok_or_else(|| std::io::Error::other("revision exhausted"))?;
    let mut f = tempfile::NamedTempFile::new_in(dir)?;
    write!(f, "{limit}")?;
    f.as_file().sync_all()?;
    f.persist(dir.join("revision.limit"))?;
    #[cfg(unix)]
    File::open(dir)?.sync_all()?;
    Ok(limit)
}
fn persist(dir: &Path, state: &State) -> std::io::Result<()> {
    let mut f = tempfile::NamedTempFile::new_in(dir)?;
    serde_json::to_writer(f.as_file_mut(), state)?;
    f.flush()?;
    f.as_file().sync_all()?;
    f.persist(dir.join("session.json"))?;
    #[cfg(unix)]
    File::open(dir)?.sync_all()?;
    Ok(())
}
fn valid_secret(s: &str) -> bool {
    s.len() >= 32 && s.len() <= 512 && s.bytes().all(|b| b.is_ascii_graphic())
}
impl Authority {
    fn open(c: &Config, managed: bool) -> std::io::Result<Self> {
        use std::io::Error as IoError;
        if !valid_secret(&c.reader_token)
            || !valid_secret(&c.writer_token)
            || c.reader_token == c.writer_token
        {
            return Err(IoError::other(
                "configure two distinct strong random Bearer secrets (at least 32 characters)",
            ));
        }
        if c.fleet_session_id.is_empty() || c.fleet_session_id.len() > 128 {
            return Err(IoError::other("invalid session ID"));
        }
        fs::create_dir_all(&c.state_dir)?;
        let lock = File::options()
            .read(true)
            .write(true)
            .create(true)
            .truncate(false)
            .open(c.state_dir.join("authority.lock"))?;
        lock.try_lock()
            .map_err(|_| IoError::other("fleet authority already owns this ledger"))?;
        let path = c.state_dir.join("session.json");
        let mut s = match File::open(path) {
            Ok(f) => serde_json::from_reader::<_, State>(f).map_err(IoError::other)?,
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => {
                let mut state = State::new(&c.fleet_session_id, &c.writer_token);
                state.managed = managed;
                state
            }
            Err(e) => return Err(e),
        };
        if s.fleet_session_id != c.fleet_session_id {
            return Err(IoError::other("session ID mismatch"));
        }
        if s.managed != managed {
            return Err(IoError::other("ledger launch mode mismatch"));
        }
        if hash(&c.reader_token) == s.writer_hash {
            return Err(IoError::other(
                "reader and current writer tokens must differ",
            ));
        }
        if managed && hash(&c.writer_token) != s.writer_hash {
            if !s.fence_members.is_empty() {
                return Err(IoError::other("managed ledger has an unresolved LAN fence"));
            }
            s.writer_hash = hash(&c.writer_token);
            s.leader_epoch = s
                .leader_epoch
                .checked_add(1)
                .ok_or_else(|| IoError::other("leader epoch exhausted"))?;
        }
        s.clear_legacy_success_reasons();
        s.expire(u64::MAX);
        let previous = match fs::read_to_string(c.state_dir.join("revision.limit")) {
            Ok(v) => v.trim().parse::<u64>().map_err(IoError::other)?,
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => 0,
            Err(e) => return Err(e),
        };
        s.revision = s
            .revision
            .max(previous)
            .checked_add(1)
            .ok_or_else(|| IoError::other("revision exhausted"))?;
        let revision_limit = reserve(&c.state_dir, s.revision)?;
        persist(&c.state_dir, &s)?;
        Ok(Self {
            dir: c.state_dir.clone(),
            state: s,
            reader_hash: hash(&c.reader_token),
            revision_limit,
            auto_register: c.auto_register,
            _lock: lock,
        })
    }
    fn handle(
        &mut self,
        method: &Method,
        path: &str,
        token: &str,
        b: &Value,
        query: &str,
        etag: &str,
    ) -> state::Result<(Value, Option<String>)> {
        let presented = hash(token);
        let writer = bool::from(
            presented
                .as_bytes()
                .ct_eq(self.state.writer_hash.as_bytes()),
        );
        if !writer && !bool::from(presented.as_bytes().ct_eq(self.reader_hash.as_bytes())) {
            return Err(Error("UNAUTHORIZED", "credential rejected".into()));
        }
        if method != Method::GET && !writer {
            return Err(Error("FORBIDDEN", "writer role required".into()));
        }
        if self.revision_limit.saturating_sub(self.state.revision) < 3 {
            self.revision_limit = reserve(&self.dir, self.revision_limit)
                .map_err(|_| Error("STORAGE_UNAVAILABLE", "revision reservation failed".into()))?;
        }
        if self.state.expire(state::now()) {
            self.state.revision += 1;
        }
        if method == Method::GET {
            if path == "/roster" {
                let mut roster = self.state.roster();
                roster["fleet_session_id"] = json!(self.state.fleet_session_id);
                roster["leader_epoch"] = json!(self.state.leader_epoch.to_string());
                roster["role"] = json!(if writer { "writer" } else { "reader" });
                return Ok((roster, None));
            }
            if path == "/snapshot" {
                let full = match query {
                    "" => true,
                    "layers=refs" => false,
                    _ => return Err(Error("INVALID_ARGUMENT", "unknown snapshot query".into())),
                };
                let tag = format!("\"snapshot-{}-{}\"", self.state.revision, full);
                return Ok((
                    if tag == etag {
                        Value::Null
                    } else {
                        self.state.snapshot(full)
                    },
                    Some(tag),
                ));
            }
            if path == "/reference/grid" || path.starts_with("/grids/") {
                let rev = query
                    .strip_prefix("revision=")
                    .ok_or_else(|| Error("INVALID_ARGUMENT", "grid revision required".into()))?;
                let grid = if let Some(id) = path.strip_prefix("/grids/") {
                    self.state.grid(id, rev)?
                } else {
                    self.state.reference_grid(rev)?
                };
                let tag = hash(&format!("{path}|{}|{rev}", grid["binding"]));
                let tag = format!("\"{tag}\"");
                return Ok((
                    if tag == etag {
                        Value::Null
                    } else {
                        grid.clone()
                    },
                    Some(tag),
                ));
            }
            if let Some(id) = path.strip_prefix("/dispatch/") {
                return Ok((self.state.get_dispatch(id)?, None));
            }
        }
        if method != Method::POST {
            return Err(Error("NOT_FOUND", "unknown operation".into()));
        }
        if !self.state.fence_members.is_empty()
            && matches!(path, "/dispatch/prepare" | "/references/prepare")
        {
            return Err(Error(
                "FENCED",
                "vehicle gateways have not all acknowledged the new writer epoch".into(),
            ));
        }
        if path == "/members" && self.state.telemetry_only(b, self.auto_register) {
            let result = self.state.member(b, false)?;
            self.state.revision += 1;
            return Ok((result, None));
        }
        if path == "/references/prepare" && b["start"] == false {
            let result = self.state.reference(b)?;
            return Ok((result, None));
        }
        let mut next = self.state.clone();
        let result = match path {
            "/members" => next.member(b, self.auto_register)?,
            "/roster" => next.set_roster(b)?,
            "/registrations" => {
                let previous = self
                    .state
                    .members
                    .get(b["vehicle_id"].as_str().unwrap_or(""))
                    .map(|m| m.registration_revision());
                let result = next.register(b)?;
                if previous == result["registration"]["registration_revision"].as_str() {
                    return Ok((result, None));
                }
                result
            }
            "/registrations/invalidate" => next.invalidate_registration(b)?,
            "/registrations/confirm" => next.confirm_candidate(b)?,
            "/dispatch/prepare" => next.prepare(b)?,
            "/dispatch/feedback" => next.feedback(b)?,
            "/references/prepare" => next.reference(b)?,
            "/handover" => {
                next.check_epoch(b)?;
                let new = b["new_writer_token"]
                    .as_str()
                    .filter(|s| valid_secret(s))
                    .ok_or_else(|| {
                        Error(
                            "INVALID_ARGUMENT",
                            "new writer token must contain at least 32 random characters".into(),
                        )
                    })?;
                let new = hash(new);
                if new == self.reader_hash || new == next.writer_hash {
                    return Err(Error(
                        "INVALID_ARGUMENT",
                        "replacement token must be distinct".into(),
                    ));
                }
                next.writer_hash = new;
                next.leader_epoch += 1;
                next.fence_members = next.members.keys().cloned().collect();
                next.fence_revision = next.revision + 1;
                json!({"leader_epoch":next.leader_epoch.to_string(),"waiting_for":next.fence_members})
            }
            "/handover/confirm" => {
                next.check_epoch(b)?;
                let acks = b["acknowledgements"]
                    .as_array()
                    .filter(|it| it.len() <= 32)
                    .ok_or_else(|| Error("INVALID_ARGUMENT", "acknowledgements required".into()))?;
                for ack in acks {
                    let id = ack["vehicle_id"].as_str().ok_or_else(|| {
                        Error("INVALID_ARGUMENT", "missing gateway identity".into())
                    })?;
                    let rev = ack["revision"].as_str().and_then(|s| s.parse::<u64>().ok());
                    if !next.members.contains_key(id)
                        || ack["fleet_session_id"] != next.fleet_session_id
                        || ack["leader_epoch"]
                            .as_str()
                            .and_then(|v| v.parse::<u64>().ok())
                            != Some(next.leader_epoch)
                        || rev.is_none_or(|v| v < next.fence_revision || v > next.revision)
                    {
                        return Err(Error(
                            "FENCED",
                            "wrong gateway acknowledgement or epoch".into(),
                        ));
                    }
                    next.fence_members.retain(|m| m != id);
                }
                json!({"leader_epoch":next.leader_epoch.to_string(),"waiting_for":next.fence_members})
            }
            _ => return Err(Error("NOT_FOUND", "unknown operation".into())),
        };
        next.revision += 1;
        persist(&self.dir, &next)
            .map_err(|_| Error("STORAGE_UNAVAILABLE", "cannot persist ledger".into()))?;
        self.state = next;
        Ok((result, None))
    }
}
fn response(result: state::Result<(Value, Option<String>)>) -> Response<Full<Bytes>> {
    let (code, v, tag) = match result {
        Ok((v, tag)) => (
            if tag.is_some() && v.is_null() {
                304
            } else {
                200
            },
            v,
            tag,
        ),
        Err(Error(code, detail)) => {
            let status = match code {
                "UNAUTHORIZED" => 401,
                "FORBIDDEN" => 403,
                "NOT_FOUND" => 404,
                "STALE_CONTEXT"
                | "FENCED"
                | "ID_CONFLICT"
                | "NOT_READY"
                | "CANDIDATE_RECHECK_FAILED" => 409,
                "LIMIT" => 422,
                "STORAGE_UNAVAILABLE" | "BUSY" => 503,
                "TOO_LARGE" => 413,
                _ => 400,
            };
            (
                status,
                json!({"error":{"code":code,"message":detail}}),
                None,
            )
        }
    };
    let mut builder = Response::builder()
        .status(StatusCode::from_u16(code).unwrap())
        .header(header::CONTENT_TYPE, "application/json")
        .header(header::CACHE_CONTROL, "private, no-cache");
    if let Some(tag) = tag {
        builder = builder.header(header::ETAG, tag)
    }
    builder
        .body(Full::new(if code == 304 {
            Bytes::new()
        } else {
            Bytes::from(v.to_string())
        }))
        .unwrap()
}

async fn request(
    state: Arc<Mutex<Authority>>,
    r: Request<Incoming>,
) -> state::Result<(Value, Option<String>)> {
    let token = r
        .headers()
        .get(header::AUTHORIZATION)
        .and_then(|h| h.to_str().ok())
        .and_then(|v| v.strip_prefix("Bearer "))
        .filter(|t| valid_secret(t))
        .ok_or_else(|| Error("UNAUTHORIZED", "Bearer token required".into()))?
        .to_owned();
    let path = r
        .uri()
        .path()
        .strip_prefix("/fleet/v1")
        .ok_or_else(|| Error("NOT_FOUND", "unknown route".into()))?
        .to_owned();
    let method = r.method().clone();
    let query = r.uri().query().unwrap_or_default().to_owned();
    let etag = r
        .headers()
        .get(header::IF_NONE_MATCH)
        .and_then(|h| h.to_str().ok())
        .unwrap_or_default()
        .to_owned();
    // Do not accept credentials supplied by browser cookies, forms or cross-origin scripts.
    if r.headers().contains_key(header::ORIGIN) {
        return Err(Error("FORBIDDEN", "use authenticated native client".into()));
    }
    let b = if method == Method::GET {
        Value::Null
    } else {
        if !r
            .headers()
            .get(header::CONTENT_TYPE)
            .and_then(|h| h.to_str().ok())
            .is_some_and(|s| s.split(';').next() == Some("application/json"))
        {
            return Err(Error(
                "INVALID_ARGUMENT",
                "Content-Type application/json required".into(),
            ));
        }
        let bytes = Limited::new(r.into_body(), 786432)
            .collect()
            .await
            .map_err(|_| Error("TOO_LARGE", "body limit exceeded".into()))?
            .to_bytes();
        serde_json::from_slice(&bytes)
            .map_err(|_| Error("INVALID_ARGUMENT", "invalid JSON".into()))?
    };
    tokio::task::spawn_blocking(move || {
        state
            .lock()
            .map_err(|_| Error("BUSY", "ledger unavailable".into()))?
            .handle(&method, &path, &token, &b, &query, &etag)
    })
    .await
    .map_err(|_| Error("BUSY", "worker interrupted".into()))?
}
async fn serve<S: AsyncRead + AsyncWrite + Unpin + Send + 'static>(
    io: S,
    s: Arc<Mutex<Authority>>,
) {
    let app = service_fn(move |r| {
        let s = s.clone();
        async move { Ok::<_, Infallible>(response(request(s, r).await)) }
    });
    let _ = http1::Builder::new()
        .keep_alive(false)
        .serve_connection(TokioIo::new(io), app)
        .await;
}
#[tokio::main]
async fn main() -> Result<(), Box<dyn std::error::Error>> {
    let input = std::env::args_os()
        .nth(1)
        .ok_or("usage: zkxs-fleet-coordinator path/to/config.json")?;
    let (cfg, shutdown) = if input == "--managed-stdio" {
        let (config_tx, config_rx) = tokio::sync::oneshot::channel();
        let (shutdown_tx, shutdown_rx) = tokio::sync::oneshot::channel();
        std::thread::spawn(move || {
            let mut input = std::io::stdin().lock();
            let mut line = Vec::new();
            let result = input.by_ref().take(65537).read_until(b'\n', &mut line);
            if result.is_err() || line.len() > 65536 || line.last() != Some(&b'\n') {
                return;
            }
            if config_tx
                .send(serde_json::from_slice::<Config>(&line))
                .is_ok()
            {
                let _ = input.read(&mut [0; 1]);
                let _ = shutdown_tx.send(());
            }
        });
        let cfg = config_rx
            .await
            .map_err(|_| "missing managed configuration")?
            .map_err(|_| "invalid managed configuration")?;
        if cfg.listen != SocketAddr::from((Ipv4Addr::LOCALHOST, 0))
            || !cfg.auto_register
            || cfg.tls_cert_pem.is_some()
            || cfg.tls_key_pem.is_some()
            || cfg.advertise_mdns.is_some()
        {
            return Err("managed configuration requires IPv4 loopback port zero, auto-registration, and no TLS or mDNS".into());
        }
        (cfg, Some(shutdown_rx))
    } else {
        (serde_json::from_reader(File::open(input)?)?, None)
    };
    let managed = shutdown.is_some();
    let tls = match (&cfg.tls_cert_pem, &cfg.tls_key_pem) {
        (Some(cert), Some(key)) => {
            let certs =
                CertificateDer::pem_file_iter(cert)?.collect::<std::result::Result<Vec<_>, _>>()?;
            let key = PrivateKeyDer::from_pem_file(key)?;
            Some(TlsAcceptor::from(Arc::new(
                rustls::ServerConfig::builder()
                    .with_no_client_auth()
                    .with_single_cert(certs, key)?,
            )))
        }
        (None, None) if cfg.listen.ip().is_loopback() => None,
        _ => return Err("non-loopback listener requires TLS certificate and private key".into()),
    };
    let state = Arc::new(Mutex::new(Authority::open(&cfg, managed)?));
    let sock = TcpListener::bind(cfg.listen).await?;
    let address = sock.local_addr()?;
    let _discovery = if let Some(name) = &cfg.advertise_mdns {
        if tls.is_none() || address.ip().is_loopback() || address.ip().is_unspecified() {
            return Err("mDNS requires TLS and a specific LAN bind address".into());
        }
        let hostname = format!("zkxs-fleet-{}.local.", &hash(&cfg.fleet_session_id)[..10]);
        let service = ServiceInfo::new(
            "_zkxs-fleet._tcp.local.",
            name,
            &hostname,
            address.ip(),
            address.port(),
            &[("sid", cfg.fleet_session_id.as_str()), ("v", "1")][..],
        )?;
        let daemon = ServiceDaemon::new()?;
        daemon.register(service)?;
        Some(daemon)
    } else {
        None
    };
    if managed {
        println!("{}", json!({"port": address.port()}));
        std::io::stdout().flush()?;
    }
    eprintln!("fleet coordinator listening on {address}");
    let concurrent = Arc::new(Semaphore::new(24));
    let connections = async {
        loop {
            let Ok(permit) = concurrent.clone().acquire_owned().await else {
                return Ok::<(), std::io::Error>(());
            };
            let (io, _) = sock.accept().await?;
            let (s, tls) = (state.clone(), tls.clone());
            tokio::spawn(async move {
                let _permit = permit;
                let _ = tokio::time::timeout(Duration::from_secs(15), async move {
                    if let Some(tls) = tls {
                        if let Ok(io) = tls.accept(io).await {
                            serve(io, s).await
                        }
                    } else {
                        serve(io, s).await
                    }
                })
                .await;
            });
        }
    };
    if let Some(shutdown) = shutdown {
        tokio::select! {
            result = connections => result?,
            _ = shutdown => (),
        }
    } else {
        connections.await?;
    }
    Ok(())
}
