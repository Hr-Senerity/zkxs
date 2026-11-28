use crate::{
    geometry::Pose,
    grid::{align, recheck_candidate, DiagnosticCandidate, Grid},
};
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use sha2::{Digest, Sha256};
use std::collections::BTreeMap;
use uuid::Uuid;

#[derive(Clone, Debug)]
pub struct Error(pub &'static str, pub String);
pub type Result<T> = std::result::Result<T, Error>;
fn err(code: &'static str, detail: &str) -> Error {
    Error(code, detail.to_string())
}
pub fn hash(token: &str) -> String {
    format!("{:x}", Sha256::digest(token.as_bytes()))
}
pub fn now() -> u64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .unwrap_or_default()
        .as_millis() as u64
}
fn id(v: &Value) -> Result<&str> {
    v.as_str()
        .filter(|s| {
            !s.is_empty()
                && s.len() <= 128
                && s.bytes()
                    .all(|b| b.is_ascii_alphanumeric() || b"-_.:".contains(&b))
        })
        .ok_or_else(|| err("INVALID_ARGUMENT", "invalid ID"))
}
fn dec(v: &Value) -> Option<u64> {
    let raw = v.as_str()?;
    let n = raw.parse::<u64>().ok()?;
    (raw == n.to_string()).then_some(n)
}
fn pose(v: &Value) -> Result<Pose> {
    serde_json::from_value::<Pose>(v.clone())
        .ok()
        .filter(|p| p.valid())
        .ok_or_else(|| err("INVALID_ARGUMENT", "invalid SE(2) pose"))
}
fn binding(v: &Value) -> Result<Value> {
    if v.is_null() {
        return Ok(Value::Null);
    }
    if v["frame_id"] != "map" || dec(&v["coordinate_epoch"]).is_none() {
        return Err(err(
            "INVALID_ARGUMENT",
            "missing map binding coordinate_epoch",
        ));
    }
    let mut key =
        json!({"kind":v["kind"],"frame_id":"map","coordinate_epoch":v["coordinate_epoch"]});
    match v["kind"].as_str() {
        Some("saved_map") => {
            key["map_id"] = json!(id(&v["map_id"])?);
            key["version"] = json!(id(&v["version"])?);
        }
        Some("localization_session") => {
            key["localization_session_id"] = json!(id(&v["localization_session_id"])?);
        }
        _ => return Err(err("INVALID_ARGUMENT", "unknown map binding")),
    }
    Ok(key)
}

#[derive(Clone, Serialize, Deserialize)]
pub struct Registration {
    status: String,
    pub registration_revision: String,
    pub transform: Option<Pose>,
    reason: Option<String>,
    via_vehicle_id: Option<String>,
    quality: Value,
}
impl Registration {
    fn pending() -> Self {
        Self {
            status: "PENDING".into(),
            registration_revision: "0".into(),
            transform: None,
            reason: Some("REGISTRATION_REQUIRED".into()),
            via_vehicle_id: None,
            quality: Value::Null,
        }
    }
    fn accepted(rev: u64, t: Pose, via: Option<String>, quality: Value) -> Self {
        Self {
            status: "VALID".into(),
            registration_revision: rev.to_string(),
            transform: Some(t),
            reason: None,
            via_vehicle_id: via,
            quality,
        }
    }
}

#[derive(Clone, Serialize, Deserialize)]
struct DiagnosticMap {
    vehicle_id: String,
    binding: Value,
    grid_revision: Value,
}

impl DiagnosticMap {
    fn capture(member: &Member) -> Self {
        Self {
            vehicle_id: member.vehicle_id.clone(),
            binding: member.binding.clone(),
            grid_revision: member.grid["grid_revision"].clone(),
        }
    }

    fn matches(&self, member: &Member) -> bool {
        self.vehicle_id == member.vehicle_id
            && self.binding == member.binding
            && self.grid_revision == member.grid["grid_revision"]
    }
}

#[derive(Clone, Serialize, Deserialize)]
struct MatchDiagnostics {
    registration_revision: String,
    reference_version: String,
    source: DiagnosticMap,
    via: DiagnosticMap,
    via_revision: String,
    reference_snapshot: bool,
    candidates: Vec<DiagnosticCandidate>,
}

impl MatchDiagnostics {
    fn via_ref(&self) -> Value {
        let mut via = json!(self.via);
        if self.reference_snapshot {
            via["reference_snapshot"] = json!(true);
        }
        via
    }
}

#[derive(Clone, Serialize, Deserialize)]
pub struct Member {
    vehicle_id: String,
    online: bool,
    binding: Value,
    pose: Option<Pose>,
    grid: Value,
    map_digest: Option<String>,
    #[serde(default)]
    map_digest_revoked: bool,
    registration: Registration,
    pose_seq: Option<String>,
    pose_sample_unix_ms: Option<u64>,
    seen_unix_ms: u64,
    #[serde(default)]
    continuous_follow: bool,
    #[serde(default)]
    binding_unavailable: bool,
    #[serde(default)]
    retired_bindings: std::collections::BTreeSet<String>,
    #[serde(default)]
    match_attempt: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    diagnostics: Option<MatchDiagnostics>,
    #[serde(default)]
    require_geometry: bool,
}
impl Member {
    pub fn registration_revision(&self) -> &str {
        &self.registration.registration_revision
    }
    fn can_confirm_candidate(&self, candidate: &DiagnosticCandidate) -> bool {
        self.registration.status == "PENDING"
            && self.registration.reason.as_deref() == Some("AMBIGUOUS_MATCH")
            && candidate.passes_quality
            && candidate.candidate_id.is_some()
            && candidate.source_to_via.is_some()
    }
    fn view(&self, include_grid: bool) -> Value {
        let mut v = json!({"vehicle_id":self.vehicle_id,"online":self.online,"binding":self.binding,"pose":self.pose,
            "registration":self.registration,"seen_unix_ms":self.seen_unix_ms,"pose_sample_unix_ms":self.pose_sample_unix_ms,
            "pose_seq":self.pose_seq,"grid":null,"grid_ref":null,"capabilities":{"fleet_continuous_follow":self.continuous_follow}});
        if self.online && self.binding_unavailable {
            v["binding"] = Value::Null;
            v["registration"]["status"] = json!("PENDING");
            v["registration"]["reason"] = json!("LOCAL_BINDING_UNAVAILABLE");
            v["registration"]["transform"] = Value::Null;
        } else if !self.grid.is_null() {
            v["grid_ref"] = json!({"vehicle_id":self.vehicle_id,"binding":self.binding,"grid_revision":self.grid["grid_revision"]});
            if include_grid {
                v["grid"] = self.grid.clone()
            }
        }
        v
    }
    fn new(name: &str) -> Self {
        Self {
            vehicle_id: name.into(),
            online: false,
            binding: Value::Null,
            pose: None,
            grid: Value::Null,
            map_digest: None,
            map_digest_revoked: false,
            registration: Registration::pending(),
            pose_seq: None,
            pose_sample_unix_ms: None,
            seen_unix_ms: 0,
            continuous_follow: false,
            binding_unavailable: false,
            retired_bindings: Default::default(),
            match_attempt: None,
            diagnostics: None,
            require_geometry: false,
        }
    }
}
#[derive(Clone, Serialize, Deserialize)]
struct Job {
    fingerprint: String,
    output: Value,
}
#[derive(Clone, Serialize, Deserialize)]
struct Stream {
    context: String,
    task_ids: BTreeMap<String, String>,
    #[serde(skip)]
    deadline: Option<std::time::Instant>,
    #[serde(skip)]
    sequence: u64,
}
#[derive(Clone, Serialize, Deserialize)]
pub struct State {
    pub fleet_session_id: String,
    pub leader_epoch: u64,
    pub revision: u64,
    pub writer_hash: String,
    #[serde(default)]
    pub managed: bool,
    reference_version: u64,
    anchor_id: Option<String>,
    anchor: Option<Member>,
    pub members: BTreeMap<String, Member>,
    #[serde(default)]
    roster: Option<Vec<String>>,
    jobs: BTreeMap<String, Job>,
    #[serde(default)]
    streams: BTreeMap<String, Stream>,
    #[serde(default)]
    pub fence_members: Vec<String>,
    #[serde(default)]
    pub fence_revision: u64,
}
impl State {
    pub fn new(session: &str, writer: &str) -> Self {
        Self {
            fleet_session_id: session.into(),
            leader_epoch: 1,
            revision: 0,
            reference_version: 1,
            anchor_id: None,
            anchor: None,
            writer_hash: hash(writer),
            managed: false,
            members: BTreeMap::new(),
            roster: None,
            jobs: BTreeMap::new(),
            streams: BTreeMap::new(),
            fence_members: Vec::new(),
            fence_revision: 0,
        }
    }
    pub fn snapshot(&self, include_grids: bool) -> Value {
        let members = self
            .members
            .values()
            .filter(|member| self.in_roster(&member.vehicle_id))
            .map(|member| self.member_view(member, include_grids))
            .collect::<Vec<_>>();
        let reference = self.anchor.as_ref().filter(|anchor| !anchor.grid.is_null());
        let reference_grid_ref = reference.map(|anchor| {
            json!({
                "vehicle_id": anchor.vehicle_id,
                "binding": anchor.binding,
                "grid_revision": anchor.grid["grid_revision"],
            })
        });
        let reference_grid = reference
            .filter(|anchor| {
                include_grids
                    && (!self.in_roster(&anchor.vehicle_id)
                        || !self.members.get(&anchor.vehicle_id).is_some_and(|member| {
                            !member.binding_unavailable && member.grid == anchor.grid
                        }))
            })
            .map(|anchor| &anchor.grid);
        json!({
            "fleet_session_id": self.fleet_session_id,
            "leader_epoch": self.leader_epoch.to_string(),
            "revision": self.revision.to_string(),
            "view": {
                "reference_version": self.reference_version.to_string(),
                "anchor_vehicle_id": self.anchor_id,
                "reference_grid_ref": reference_grid_ref,
                "reference_grid": reference_grid,
                "handover_waiting_for": self.fence_members,
                "members": members,
            }
        })
    }
    fn member_view(&self, member: &Member, include_grid: bool) -> Value {
        let mut row = member.view(include_grid);
        if let Some((diagnostic, _, via_to_fleet)) = self.current_diagnostics(member) {
            let candidates: Vec<_> = diagnostic
                .candidates
                .iter()
                .map(|candidate| {
                    let mut row = json!({
                        "scored_direction": candidate.scored_direction,
                        "score": candidate.score,
                        "known_overlap": candidate.known_overlap,
                        "angle_delta_deg": candidate.angle_delta_deg,
                    });
                    if let Some((id, transform)) = candidate
                        .candidate_id
                        .as_deref()
                        .zip(candidate.source_to_via)
                    {
                        row["candidate_id"] = json!(id);
                        row["preview_transform"] = json!(via_to_fleet.compose(transform));
                        row["confirmable"] = json!(member.can_confirm_candidate(candidate));
                    }
                    row
                })
                .collect();
            row["registration"]["diagnostics"] = json!({
                "registration_revision": diagnostic.registration_revision,
                "reference_version": diagnostic.reference_version,
                "source": diagnostic.source,
                "via": diagnostic.via_ref(),
                "candidates": candidates,
            });
        }
        row
    }
    fn current_diagnostics<'a>(
        &'a self,
        member: &'a Member,
    ) -> Option<(&'a MatchDiagnostics, &'a Member, Pose)> {
        let diagnostic = member.diagnostics.as_ref()?;
        if !member.online
            || member.binding_unavailable
            || !self.in_roster(&member.vehicle_id)
            || diagnostic.registration_revision != member.registration_revision()
            || diagnostic.reference_version != self.reference_version.to_string()
            || !diagnostic.source.matches(member)
        {
            return None;
        }
        let via = if diagnostic.reference_snapshot {
            self.anchor.as_ref()
        } else {
            self.members.get(&diagnostic.via.vehicle_id).filter(|via| {
                self.in_roster(&via.vehicle_id) && via.online && !via.binding_unavailable
            })
        }?;
        if diagnostic.via_revision != via.registration_revision() || !diagnostic.via.matches(via) {
            return None;
        }
        Some((diagnostic, via, via.registration.transform?))
    }
    fn in_roster(&self, id: &str) -> bool {
        self.roster
            .as_ref()
            .is_none_or(|roster| roster.iter().any(|member| member == id))
    }
    pub fn reference_grid(&self, revision: &str) -> Result<&Value> {
        let anchor = self
            .anchor
            .as_ref()
            .filter(|anchor| !anchor.grid.is_null())
            .ok_or_else(|| err("NOT_FOUND", "reference grid"))?;
        if anchor.grid["grid_revision"] != revision {
            return Err(err("STALE_CONTEXT", "reference grid changed"));
        }
        Ok(&anchor.grid)
    }
    pub fn grid(&self, id: &str, revision: &str) -> Result<&Value> {
        if !self.in_roster(id) {
            return Err(err("NOT_FOUND", "vehicle"));
        }
        let m = self
            .members
            .get(id)
            .ok_or_else(|| err("NOT_FOUND", "vehicle"))?;
        if m.binding_unavailable || m.grid.is_null() || m.grid["grid_revision"] != revision {
            return Err(err("STALE_CONTEXT", "grid changed"));
        }
        Ok(&m.grid)
    }
    pub fn roster(&self) -> Value {
        json!({"vehicle_ids": self.roster})
    }
    pub fn set_roster(&mut self, b: &Value) -> Result<Value> {
        self.check_epoch(b)?;
        let requested = b["vehicle_ids"]
            .as_array()
            .filter(|ids| ids.len() <= 32)
            .ok_or_else(|| err("INVALID_ARGUMENT", "vehicle_ids must contain up to 32 IDs"))?;
        let mut vehicles = Vec::with_capacity(requested.len());
        for item in requested {
            let name = id(item)?;
            if vehicles.iter().any(|stored| stored == name) {
                return Err(err("INVALID_ARGUMENT", "duplicate vehicle ID"));
            }
            vehicles.push(name.to_owned());
        }
        for (name, member) in &mut self.members {
            if !vehicles.contains(name) {
                member.online = false;
                member.pose = None;
                member.pose_seq = None;
                member.pose_sample_unix_ms = None;
            }
        }
        self.roster = Some(vehicles);
        Ok(self.roster())
    }
    pub fn telemetry_only(&self, b: &Value, auto_register: bool) -> bool {
        let Some(id) = b["vehicle_id"].as_str() else {
            return false;
        };
        let Some(m) = self.members.get(id) else {
            return false;
        };
        let same_binding =
            b["online"] == false || binding(&b["binding"]).ok().as_ref() == Some(&m.binding);
        let changes_matching_input = auto_register
            && b["online"] == true
            && (!m.online
                || m.binding_unavailable
                || (!b["grid"].is_null() && b["grid"] != m.grid));
        // Keep accepted registration snapshots on disk. Grid growth and new live readings
        // can be re-fetched from the vehicle when the authority restarts.
        !changes_matching_input
            && same_binding
            && (b["map_digest_revoked"] != true || m.map_digest_revoked)
            && b.get("map_digest")
                .and_then(Value::as_str)
                .is_none_or(|v| Some(v) == m.map_digest.as_deref())
            && (b["grid"].is_null() || !m.grid.is_null())
            && self.anchor_id.is_some()
    }
    pub fn check_epoch(&self, b: &Value) -> Result<()> {
        if dec(&b["leader_epoch"]) == Some(self.leader_epoch) {
            Ok(())
        } else {
            Err(err("FENCED", "writer epoch changed"))
        }
    }
    pub fn get_dispatch(&self, id: &str) -> Result<Value> {
        self.jobs
            .get(id)
            .map(|j| j.output.clone())
            .ok_or_else(|| err("NOT_FOUND", "unknown dispatch"))
    }
    pub fn clear_legacy_success_reasons(&mut self) {
        for job in self.jobs.values_mut() {
            if let Some(groups) = job.output.get_mut("groups").and_then(Value::as_array_mut) {
                for row in groups {
                    if row["status"] == "SUCCEEDED" {
                        row["reason"] = Value::Null;
                    }
                }
            }
        }
    }
    pub fn expire(&mut self, at: u64) -> bool {
        let mut changed = false;
        for m in self.members.values_mut() {
            if m.online && at.saturating_sub(m.seen_unix_ms) > 5500 {
                m.online = false;
                m.pose = None;
                m.pose_seq = None;
                m.pose_sample_unix_ms = None;
                changed = true
            }
        }
        changed
    }
    fn invalidate(&mut self, source: &str) {
        let mut queue = vec![source.to_owned()];
        while let Some(owner) = queue.pop() {
            for m in self.members.values_mut() {
                if m.registration.via_vehicle_id.as_deref() == Some(owner.as_str())
                    && m.registration.status == "VALID"
                {
                    m.registration.status = "STALE".into();
                    m.registration.reason = Some("REFERENCE_CHANGED".into());
                    m.registration.transform = None;
                    m.registration.registration_revision = (self.revision + 1).to_string();
                    queue.push(m.vehicle_id.clone());
                }
            }
        }
    }
    fn revoke_archive_evidence(&mut self, member: &mut Member) {
        member.map_digest = None;
        member.map_digest_revoked = true;
        member.match_attempt = None;
        if let Some(anchor) = self.anchor.as_mut().filter(|anchor| {
            anchor.vehicle_id == member.vehicle_id && anchor.binding == member.binding
        }) {
            anchor.map_digest = None;
            anchor.map_digest_revoked = true;
        }

        let uses_archive = |m: &Member| {
            m.registration.status == "VALID"
                && m.registration.quality["method"] == "archive_identity"
        };
        let mark_stale = |m: &mut Member, revision: u64| {
            m.registration.status = "STALE".into();
            m.registration.reason = Some("ARCHIVE_EVIDENCE_REVOKED".into());
            m.registration.transform = None;
            m.registration.registration_revision = revision.to_string();
            m.match_attempt = None;
        };
        if uses_archive(member) {
            mark_stale(member, self.revision + 1);
            self.invalidate(&member.vehicle_id);
        } else {
            let mut affected = Vec::new();
            for other in self.members.values_mut() {
                if uses_archive(other)
                    && other.registration.via_vehicle_id.as_deref()
                        == Some(member.vehicle_id.as_str())
                {
                    mark_stale(other, self.revision + 1);
                    affected.push(other.vehicle_id.clone());
                }
            }
            for id in affected {
                self.invalidate(&id);
            }
        }
    }
    pub fn member(&mut self, b: &Value, auto_register: bool) -> Result<Value> {
        self.check_epoch(b)?;
        let name = id(&b["vehicle_id"])?.to_owned();
        if !self.in_roster(&name) {
            return Err(err("FORBIDDEN", "vehicle is outside the session roster"));
        }
        let online = b["online"]
            .as_bool()
            .ok_or_else(|| err("INVALID_ARGUMENT", "online required"))?;
        let key = binding(&b["binding"])?;
        let revoke = match b.get("map_digest_revoked") {
            None | Some(Value::Bool(false)) => false,
            Some(Value::Bool(true)) if b["map_digest"].is_null() => true,
            _ => return Err(err("INVALID_ARGUMENT", "invalid archive digest revocation")),
        };
        if !self.members.contains_key(&name) && self.members.len() >= 32 {
            return Err(err("LIMIT", "32 vehicles per session"));
        }
        let mut m = self
            .members
            .get(&name)
            .cloned()
            .unwrap_or_else(|| Member::new(&name));
        let changed = online && !key.is_null() && m.binding != key;
        if revoke && (!online || key["kind"] != "saved_map" || key != m.binding) {
            return Err(err(
                "STALE_CONTEXT",
                "revocation requires the current saved-map binding",
            ));
        }
        if changed {
            if m.retired_bindings.contains(&hash(&key.to_string())) {
                return Err(err(
                    "STALE_CONTEXT",
                    "delayed sample belongs to a retired map frame",
                ));
            }
            if !m.binding.is_null() {
                if m.retired_bindings.len() >= 4096 {
                    return Err(err("LIMIT", "retired binding limit reached"));
                }
                m.retired_bindings.insert(hash(&m.binding.to_string()));
            }
            m.registration = Registration::pending();
            m.match_attempt = None;
            m.diagnostics = None;
            m.require_geometry = false;
            m.registration.registration_revision = (self.revision + 1).to_string();
            m.grid = Value::Null;
            m.pose_seq = None;
            m.map_digest = None;
            m.map_digest_revoked = false;
            m.binding = key.clone();
        }
        if let Some(blob) = b.get("grid").filter(|v| !v.is_null()) {
            if !online
                || key.is_null()
                || blob["vehicle_id"] != name
                || binding(&blob["binding"])? != key
            {
                return Err(err("STALE_CONTEXT", "grid binding mismatch"));
            }
            let rev = dec(&blob["grid_revision"])
                .ok_or_else(|| err("INVALID_ARGUMENT", "invalid grid revision"))?;
            if let Some(old) = dec(&m.grid["grid_revision"]) {
                if rev < old
                    || rev == old
                        && [
                            "origin",
                            "width_px",
                            "height_px",
                            "resolution_m",
                            "encoding",
                            "png_base64",
                        ]
                        .iter()
                        .any(|k| m.grid[k] != blob[k])
                {
                    return Err(err(
                        "STALE_CONTEXT",
                        "grid revision regressed or changed content",
                    ));
                }
            }
            if blob != &m.grid {
                Grid::read(blob).map_err(|s| err("INVALID_ARGUMENT", s))?;
            }
            m.grid = blob.clone();
        }
        if let Some(d) = b.get("map_digest").and_then(Value::as_str) {
            if d.len() != 64
                || !d.bytes().all(|c| c.is_ascii_hexdigit())
                || key["kind"] != "saved_map"
            {
                return Err(err("INVALID_ARGUMENT", "invalid archive digest"));
            }
            let d = d.to_ascii_lowercase();
            if m.map_digest_revoked || m.map_digest.as_ref().is_some_and(|old| old != &d) {
                return Err(err(
                    "STALE_CONTEXT",
                    "archive contents changed within binding",
                ));
            }
            m.map_digest = Some(d);
        }
        let at = now();
        m.online = online;
        m.binding_unavailable = online && key.is_null();
        m.seen_unix_ms = at;
        if changed || !online || b.get("capabilities").is_some() {
            m.continuous_follow = online && b["capabilities"]["fleet_continuous_follow"] == true;
        }
        if online && !key.is_null() && !b["pose"].is_null() {
            let p = pose(&b["pose"])?;
            let seq = b["pose_seq"].as_str().map(str::to_owned);
            let age = b["pose_age_ms"].as_u64();
            if let (Some(seq), Some(age)) = (seq, age) {
                if dec(&json!(seq)).is_none() {
                    return Err(err("INVALID_ARGUMENT", "invalid pose_seq"));
                }
                if m.pose_seq.as_ref() != Some(&seq) {
                    m.pose_sample_unix_ms = Some(at.saturating_sub(age));
                    m.pose_seq = Some(seq);
                    m.pose = Some(p);
                }
            } else {
                m.pose = None;
                m.pose_seq = None;
                m.pose_sample_unix_ms = None;
            }
        } else {
            m.pose = None;
            m.pose_seq = None;
            m.pose_sample_unix_ms = None
        }
        if revoke && !m.map_digest_revoked {
            self.revoke_archive_evidence(&mut m);
        }
        if changed {
            self.invalidate(&name);
        }
        if self.anchor_id.is_none()
            && online
            && !m.binding_unavailable
            && !m.binding.is_null()
            && (!auto_register || !m.grid.is_null())
        {
            self.anchor_id = Some(name.clone());
            m.registration = Registration::accepted(
                self.revision + 1,
                Pose::default(),
                None,
                json!({"method":"first_map"}),
            );
            self.anchor = Some(m.clone());
        } else if self
            .anchor
            .as_ref()
            .is_some_and(|a| a.vehicle_id == name && a.binding == m.binding && a.grid.is_null())
            && !m.grid.is_null()
        {
            self.anchor = Some(m.clone());
        }
        self.members.insert(name.clone(), m);
        if auto_register {
            self.auto_register_pending()?;
        }
        Ok(self.member_view(&self.members[&name], false))
    }
    fn auto_register_pending(&mut self) -> Result<()> {
        let Some(anchor) = self.anchor.as_ref().filter(|anchor| !anchor.grid.is_null()) else {
            return Ok(());
        };
        let via = anchor.vehicle_id.clone();
        let requests: Vec<_> = self
            .members
            .values()
            .filter(|member| {
                member.online
                    && !member.binding_unavailable
                    && !member.grid.is_null()
                    && !member.map_digest_revoked
                    && (member.registration.status == "PENDING"
                        || member.registration.reason.as_deref() == Some("REFERENCE_CHANGED"))
            })
            .map(|member| {
                json!({
                    "leader_epoch": self.leader_epoch.to_string(),
                    "reference_version": self.reference_version.to_string(),
                    "vehicle_id": member.vehicle_id,
                    "binding": member.binding,
                    "via_vehicle_id": via,
                })
            })
            .collect();
        for request in requests {
            self.register_against(&request, true)?;
        }
        Ok(())
    }
    pub fn invalidate_registration(&mut self, b: &Value) -> Result<Value> {
        self.check_epoch(b)?;
        let name = id(&b["vehicle_id"])?;
        let why = b["reason"]
            .as_str()
            .filter(|s| matches!(*s, "DRIFT_CONFIRMED" | "QUALITY_LOST" | "FRAME_RESET"))
            .ok_or_else(|| err("INVALID_ARGUMENT", "explicit invalidation reason required"))?;
        let m = self
            .members
            .get_mut(name)
            .ok_or_else(|| err("NOT_FOUND", "vehicle"))?;
        if dec(&b["reference_version"]) != Some(self.reference_version)
            || binding(&b["binding"])? != m.binding
            || b["registration_revision"] != *m.registration_revision()
        {
            return Err(err("STALE_CONTEXT", "registration changed"));
        }
        m.registration.status = "STALE".into();
        m.registration.reason = Some(why.into());
        m.registration.registration_revision = (self.revision + 1).to_string();
        m.registration.transform = None;
        m.require_geometry = true;
        m.match_attempt = None;
        let view = m.view(false);
        self.invalidate(name);
        Ok(view)
    }
    pub fn register(&mut self, b: &Value) -> Result<Value> {
        self.register_against(b, false)
    }
    pub fn confirm_candidate(&mut self, b: &Value) -> Result<Value> {
        self.check_epoch(b)?;
        if b["fleet_session_id"] != self.fleet_session_id
            || dec(&b["reference_version"]) != Some(self.reference_version)
        {
            return Err(err("STALE_CONTEXT", "fleet session or reference changed"));
        }
        let name = id(&b["vehicle_id"])?;
        let candidate_id = id(&b["candidate_id"])?;
        let member = self
            .members
            .get(name)
            .ok_or_else(|| err("NOT_FOUND", "source member"))?;
        let (diagnostic, via, via_to_fleet) = self
            .current_diagnostics(member)
            .ok_or_else(|| err("STALE_CONTEXT", "no current candidate context"))?;
        if b["registration_revision"] != diagnostic.registration_revision
            || b["source"] != json!(diagnostic.source)
            || b["via"] != diagnostic.via_ref()
        {
            return Err(err(
                "STALE_CONTEXT",
                "candidate maps or registration changed",
            ));
        }
        let candidate = diagnostic
            .candidates
            .iter()
            .find(|candidate| candidate.candidate_id.as_deref() == Some(candidate_id))
            .ok_or_else(|| err("NOT_FOUND", "unknown registration candidate"))?;
        let seed = candidate
            .source_to_via
            .filter(|_| member.can_confirm_candidate(candidate))
            .ok_or_else(|| {
                err(
                    "CANDIDATE_RECHECK_FAILED",
                    "candidate is not eligible for confirmation",
                )
            })?;
        let source =
            Grid::read(&member.grid).map_err(|_| err("STALE_CONTEXT", "missing source grid"))?;
        let target =
            Grid::read(&via.grid).map_err(|_| err("STALE_CONTEXT", "missing reference grid"))?;
        let (transform, quality) = recheck_candidate(&source, &target, seed)
            .map_err(|reason| err("CANDIDATE_RECHECK_FAILED", reason))?;
        let via_id = (name != via.vehicle_id).then(|| via.vehicle_id.clone());
        let member = self.members.get_mut(name).expect("validated source member");
        member.registration = Registration::accepted(
            self.revision + 1,
            via_to_fleet.compose(transform),
            via_id,
            quality,
        );
        member.diagnostics = None;
        member.match_attempt = None;
        Ok(member.view(false))
    }
    fn register_against(&mut self, b: &Value, use_anchor: bool) -> Result<Value> {
        self.check_epoch(b)?;
        let name = id(&b["vehicle_id"])?;
        let via_id = id(&b["via_vehicle_id"])?;
        if dec(&b["reference_version"]) != Some(self.reference_version) {
            return Err(err("STALE_CONTEXT", "fleet reference version"));
        }
        let mut m = self
            .members
            .get(name)
            .cloned()
            .ok_or_else(|| err("NOT_FOUND", "source member"))?;
        if !m.online
            || m.binding_unavailable
            || m.binding.is_null()
            || binding(&b["binding"])? != m.binding
        {
            return Err(err("STALE_CONTEXT", "source binding or availability"));
        }
        if m.registration.status == "VALID" {
            return Ok(self.member_view(&m, false));
        }
        let via = self
            .members
            .get(via_id)
            .filter(|v| {
                v.registration.transform.is_some()
                    && (!use_anchor
                        || self.anchor.as_ref().is_some_and(|anchor| {
                            v.online && v.binding == anchor.binding && !v.grid.is_null()
                        }))
            })
            .or_else(|| self.anchor.as_ref().filter(|a| a.vehicle_id == via_id))
            .ok_or_else(|| err("NOT_READY", "via member has no accepted transform"))?;
        // The original reference is an immutable snapshot, so the anchor itself can
        // re-register its changed local map against that snapshot after drift.
        let vt = via
            .registration
            .transform
            .ok_or_else(|| err("NOT_READY", "via transform unavailable"))?;
        let attempt = hash(
            &json!([
                "bidirectional-v2-candidates",
                self.reference_version,
                m.binding,
                m.grid["grid_revision"],
                m.map_digest,
                via_id,
                via.binding,
                via.grid["grid_revision"],
                via.registration.registration_revision,
                b["initial"],
                m.require_geometry
            ])
            .to_string(),
        );
        if m.match_attempt.as_ref() == Some(&attempt) {
            return Ok(self.member_view(&m, false));
        }
        let same_archive = !m.require_geometry
            && m.binding["kind"] == "saved_map"
            && m.map_digest.is_some()
            && m.map_digest == via.map_digest
            && m.binding["map_id"] == via.binding["map_id"]
            && m.binding["version"] == via.binding["version"];
        let mut diagnostics = None;
        let result = if same_archive {
            Ok((Pose::default(), json!({"method":"archive_identity"})))
        } else {
            let src = Grid::read(&m.grid).map_err(|_| err("NOT_READY", "missing source grid"))?;
            let target =
                Grid::read(&via.grid).map_err(|_| err("NOT_READY", "missing reference grid"))?;
            let initial = b
                .get("initial")
                .filter(|v| !v.is_null())
                .map(pose)
                .transpose()?;
            let report = align(&src, &target, initial);
            diagnostics = Some(MatchDiagnostics {
                registration_revision: (self.revision + 1).to_string(),
                reference_version: self.reference_version.to_string(),
                source: DiagnosticMap::capture(&m),
                via: DiagnosticMap::capture(via),
                via_revision: via.registration_revision().to_owned(),
                reference_snapshot: self
                    .anchor
                    .as_ref()
                    .is_some_and(|anchor| std::ptr::eq(anchor, via)),
                candidates: report.candidates,
            });
            report.result
        };
        match result {
            Ok((t, q)) => {
                m.registration = Registration::accepted(
                    self.revision + 1,
                    vt.compose(t),
                    if name == via_id {
                        None
                    } else {
                        Some(via_id.into())
                    },
                    q,
                );
            }
            Err(why) => {
                m.registration = Registration::pending();
                m.registration.registration_revision = (self.revision + 1).to_string();
                m.registration.reason = Some(why.into());
            }
        }
        m.match_attempt = Some(attempt);
        m.diagnostics = diagnostics;
        self.members.insert(name.into(), m);
        Ok(self.member_view(&self.members[name], false))
    }
    pub fn prepare(&mut self, b: &Value) -> Result<Value> {
        self.check_epoch(b)?;
        if b["fleet_session_id"] != self.fleet_session_id
            || dec(&b["reference_version"]) != Some(self.reference_version)
        {
            return Err(err("STALE_CONTEXT", "fleet session or reference changed"));
        }
        let dispatch = id(&b["dispatch_id"])?;
        let groups = b["groups"]
            .as_array()
            .filter(|v| !v.is_empty() && v.len() <= 32)
            .ok_or_else(|| err("INVALID_ARGUMENT", "groups length"))?;
        let fingerprint = hash(&serde_json::to_string(b).unwrap());
        if let Some(job) = self.jobs.get(dispatch) {
            if fingerprint != job.fingerprint {
                return Err(err("ID_CONFLICT", "dispatch ID already used"));
            }
            for row in job.output["groups"].as_array().unwrap() {
                if row["status"] == "READY" {
                    self.eligible(row)?;
                }
            }
            return Ok(job.output.clone());
        }
        if self.jobs.len() >= 4096 {
            return Err(err("LIMIT", "session dispatch ledger is full"));
        }
        let mut seen = std::collections::BTreeSet::new();
        let mut rows = Vec::new();
        for group in groups {
            let car = id(&group["vehicle_id"])?;
            if !seen.insert(car) {
                return Err(err("INVALID_ARGUMENT", "duplicate vehicle group"));
            }
            let mut row = json!({"vehicle_id":car,"binding":group["binding"],"registration_revision":group["registration_revision"],"type":group["type"],"request_id":Uuid::new_v4().to_string(),"status":"READY",
                "fleet_context":{"fleet_session_id":self.fleet_session_id,"leader_epoch":self.leader_epoch.to_string(),"reference_version":self.reference_version.to_string(),"registration_revision":group["registration_revision"]}});
            let result = self.group_goals(group);
            match result {
                Ok(points) => row["points"] = json!(points),
                Err(e) => {
                    row["status"] = json!("REJECTED");
                    row["reason"] = json!(e.0);
                }
            }
            rows.push(row)
        }
        let output = json!({"dispatch_id":dispatch,"groups":rows});
        self.jobs.insert(
            dispatch.into(),
            Job {
                fingerprint,
                output: output.clone(),
            },
        );
        Ok(output)
    }
    fn eligible(&self, g: &Value) -> Result<Pose> {
        let car = id(&g["vehicle_id"])?;
        let m = self
            .members
            .get(car)
            .ok_or_else(|| err("NOT_FOUND", "member"))?;
        if !m.online || now().saturating_sub(m.seen_unix_ms) > 5500 {
            return Err(err("OFFLINE", "vehicle offline"));
        }
        if m.binding_unavailable
            || m.registration.status != "VALID"
            || g["registration_revision"] != m.registration.registration_revision
            || binding(&g["binding"])? != m.binding
        {
            return Err(err(
                "STALE_CONTEXT",
                "registration or local binding changed",
            ));
        }
        m.registration
            .transform
            .ok_or_else(|| err("NOT_READY", "unregistered"))
    }
    fn group_goals(&self, g: &Value) -> Result<Vec<Pose>> {
        let t = self.eligible(g)?.inverse();
        let points = g["points"]
            .as_array()
            .ok_or_else(|| err("INVALID_ARGUMENT", "missing points"))?;
        let ok = match g["type"].as_str() {
            Some("navigate_to_pose") => points.len() == 1,
            Some("navigate_through_poses") => (2..=64).contains(&points.len()),
            Some("follow_path") => (2..=256).contains(&points.len()),
            Some("follow_reference") => {
                return Err(err(
                    "FOLLOW_GUARD_REQUIRED",
                    "vehicle reference watchdog required",
                ))
            }
            _ => false,
        };
        if !ok {
            return Err(err("INVALID_ARGUMENT", "task type or number of points"));
        }
        let slot = g.get("slot").map(pose).transpose()?.unwrap_or_default();
        let offset = match g.get("parallel_offset_m") {
            None => 0.,
            Some(v) => v
                .as_f64()
                .filter(|v| v.abs() <= 1e4)
                .ok_or_else(|| err("INVALID_ARGUMENT", "parallel offset"))?,
        };
        if offset != 0. && g["type"] != "follow_path" {
            return Err(err(
                "INVALID_ARGUMENT",
                "parallel offsets require ordered path",
            ));
        }
        let points: Vec<Pose> = points.iter().map(pose).collect::<Result<_>>()?;
        let mut out = Vec::new();
        for (i, &p) in points.iter().enumerate() {
            let mut fp = p.compose(slot);
            if offset != 0. {
                let a = points[i.saturating_sub(1)];
                let b = points[(i + 1).min(points.len() - 1)];
                let (dx, dy) = (b.x_m - a.x_m, b.y_m - a.y_m);
                let len = dx.hypot(dy);
                if len < 1e-6 {
                    return Err(err("INVALID_ARGUMENT", "undefined path tangent"));
                }
                fp.x_m -= dy / len * offset;
                fp.y_m += dx / len * offset;
            }
            out.push(t.compose(fp));
        }
        Ok(out)
    }
    /// Validate an entire group before returning any reference. Vehicle watchdogs
    /// enforce the remaining lifetime even if this authority or a network hop dies.
    pub fn reference(&mut self, b: &Value) -> Result<Value> {
        self.check_epoch(b)?;
        if b["fleet_session_id"] != self.fleet_session_id
            || dec(&b["reference_version"]) != Some(self.reference_version)
        {
            return Err(err("STALE_CONTEXT", "fleet session or reference changed"));
        }
        let stream = id(&b["stream_id"])?;
        let start = b["start"]
            .as_bool()
            .ok_or_else(|| err("INVALID_ARGUMENT", "start flag required"))?;
        let resume = b["resume"] == true;
        if resume && !start {
            return Err(err(
                "INVALID_ARGUMENT",
                "resume requires a new explicit stream",
            ));
        }
        let seq = dec(&b["reference_seq"])
            .filter(|&v| v > 0)
            .ok_or_else(|| err("INVALID_ARGUMENT", "invalid reference sequence"))?;
        let previous = self.streams.get(stream).cloned();
        if start && previous.is_some() {
            return Err(err(
                "ID_CONFLICT",
                "explicit recovery requires a new stream ID",
            ));
        }
        if !start && previous.is_none() {
            return Err(err(
                "FOLLOW_WAIT",
                "unknown stream, explicit restart required",
            ));
        }
        let monotonic = std::time::Instant::now();
        if let Some(s) = &previous {
            if s.deadline.is_none_or(|v| monotonic >= v) {
                return Err(err(
                    "FOLLOW_WAIT",
                    "reference stream expired, explicit restart required",
                ));
            }
            if seq <= s.sequence {
                return Err(err("STALE_REFERENCE", "old or duplicate sequence"));
            }
        }
        if start && self.streams.len() >= 4096 {
            return Err(err("LIMIT", "session stream limit reached"));
        }
        // Any current but unsafe packet stops this stream for subsequent packets.
        if let Some(s) = self.streams.get_mut(stream) {
            s.deadline = None
        }
        let at = now();
        let issued = b["issued_at_unix_ms"]
            .as_u64()
            .or_else(|| dec(&b["issued_at_unix_ms"]))
            .ok_or_else(|| err("INVALID_ARGUMENT", "source UTC time required"))?;
        let ttl = b["ttl_ms"]
            .as_u64()
            .filter(|t| (1..=600).contains(t))
            .ok_or_else(|| err("INVALID_ARGUMENT", "TTL must be 1..600 ms"))?;
        if issued > at.saturating_add(50) || at.saturating_sub(issued) >= ttl {
            return Err(err(
                "STALE_REFERENCE",
                "reference expired or clock disagreement",
            ));
        }
        let leader = &b["leader"];
        let t = self.eligible(leader)?;
        let lead_id = id(&leader["vehicle_id"])?;
        let m = &self.members[lead_id];
        let stamp = m
            .pose_sample_unix_ms
            .filter(|s| at.saturating_sub(*s) < 500)
            .ok_or_else(|| err("LEADER_POSE_STALE", "no fresh leader pose"))?;
        let leader_fleet = t.compose(
            m.pose
                .ok_or_else(|| err("LEADER_POSE_STALE", "no leader pose"))?,
        );
        let until = issued
            .saturating_add(ttl)
            .min(at.saturating_add(ttl))
            .min(stamp.saturating_add(500));
        let followers = b["followers"]
            .as_array()
            .filter(|a| !a.is_empty() && a.len() < 32)
            .ok_or_else(|| err("INVALID_ARGUMENT", "followers required"))?;
        let spacing = match b.get("min_spacing_m") {
            None => 2.0,
            Some(value) => value
                .as_f64()
                .filter(|v| (0.5..=15.).contains(v))
                .ok_or_else(|| err("INVALID_ARGUMENT", "invalid formation minimum spacing"))?,
        };
        let mut slots = vec![Pose::default()];
        let mut fixed = BTreeMap::new();
        let mut tasks = previous
            .as_ref()
            .map(|s| s.task_ids.clone())
            .unwrap_or_default();
        let mut groups = Vec::new();
        for follower in followers {
            let name = id(&follower["vehicle_id"])?;
            let local = self.eligible(follower)?.inverse();
            if !self.members[name].continuous_follow {
                return Err(err(
                    "FOLLOW_GUARD_REQUIRED",
                    "vehicle does not advertise reference timeout and stop",
                ));
            }
            let slot = pose(&follower["slot"])?;
            if slots
                .iter()
                .any(|p| (p.x_m - slot.x_m).hypot(p.y_m - slot.y_m) + 1e-9 < spacing)
            {
                return Err(err(
                    "SLOT_SPACING",
                    "slot violates minimum spacing from leader or another follower",
                ));
            }
            slots.push(slot);
            if name == lead_id
                || fixed
                    .insert(
                        name,
                        json!([follower["binding"], follower["registration_revision"], slot]),
                    )
                    .is_some()
            {
                return Err(err("INVALID_ARGUMENT", "duplicate or self follower"));
            }
            let task = follower
                .get("task_id")
                .filter(|v| !v.is_null())
                .map(id)
                .transpose()?;
            if !start || resume {
                let task =
                    task.ok_or_else(|| err("FOLLOW_WAIT", "running vehicle task ID required"))?;
                if tasks.get(name).is_some_and(|v| v != task) {
                    return Err(err("STALE_CONTEXT", "vehicle follow task changed"));
                }
                tasks.insert(name.into(), task.into());
            } else if task.is_some() {
                return Err(err(
                    "INVALID_ARGUMENT",
                    "new follow stream creates new vehicle tasks",
                ));
            }
            let context = json!({"fleet_session_id":self.fleet_session_id,"leader_epoch":self.leader_epoch.to_string(),
                "reference_version":self.reference_version.to_string(),"registration_revision":follower["registration_revision"]});
            groups.push(json!({"vehicle_id":name,"task_id":task,"type":"continuous_follow","binding":follower["binding"],
                "request_id":Uuid::new_v4().to_string(),"goal":local.compose(leader_fleet.compose(slot)),"fleet_context":context,
                "reference_seq":seq.to_string(),"ttl_ms":until-at,"expires_at_unix_ms":until.to_string(),
                "operation":if resume{"resume"}else if start{"start"}else{"reference"}}));
        }
        let context = hash(&json!([self.leader_epoch, leader, fixed, spacing]).to_string());
        if previous.is_some_and(|s| s.context != context) {
            return Err(err(
                "STALE_CONTEXT",
                "leader, slots or registered member set changed",
            ));
        }
        self.streams.insert(
            stream.into(),
            Stream {
                context,
                task_ids: tasks,
                sequence: seq,
                deadline: Some(monotonic + std::time::Duration::from_millis(until - at)),
            },
        );
        Ok(
            json!({"stream_id":stream,"reference_seq":seq.to_string(),"expires_at_unix_ms":until.to_string(),"status":"READY","groups":groups}),
        )
    }
    pub fn feedback(&mut self, b: &Value) -> Result<Value> {
        self.check_epoch(b)?;
        let job = self
            .jobs
            .get_mut(id(&b["dispatch_id"])?)
            .ok_or_else(|| err("NOT_FOUND", "dispatch"))?;
        let row = job.output["groups"]
            .as_array_mut()
            .unwrap()
            .iter_mut()
            .find(|r| r["vehicle_id"] == b["vehicle_id"] && r["request_id"] == b["request_id"])
            .ok_or_else(|| err("STALE_CONTEXT", "unknown member request"))?;
        let next = id(&b["status"])?;
        let terminal = |s: &str| matches!(s, "SUCCEEDED" | "CANCELED" | "FAILED" | "REJECTED");
        let old = row["status"].as_str().unwrap_or("");
        if terminal(old) && old != next
            || old != "READY" && next == "READY"
            || old == "RUNNING" && next == "ACCEPTED"
        {
            return Err(err("STALE_CONTEXT", "outdated status"));
        }
        if !matches!(
            next,
            "ACCEPTED"
                | "RUNNING"
                | "WAIT_ESTOP"
                | "BLOCKED"
                | "SUCCEEDED"
                | "CANCELED"
                | "FAILED"
                | "REJECTED"
                | "UNKNOWN"
        ) {
            return Err(err("INVALID_ARGUMENT", "unknown task status"));
        }
        let reason = b
            .get("reason")
            .filter(|v| !v.is_null())
            .map(|reason| {
                reason
                    .as_str()
                    .filter(|v| v.len() <= 512)
                    .ok_or_else(|| err("INVALID_ARGUMENT", "invalid reason"))
            })
            .transpose()?;
        let clear_reason = next == "SUCCEEDED" || (old != next && reason.is_none());
        if let Some(task) = b.get("task_id") {
            let task = id(task)?;
            if row["task_id"].as_str().is_some_and(|old| old != task) {
                return Err(err("STALE_CONTEXT", "task ID changed"));
            }
            row["task_id"] = json!(task);
        }
        row["status"] = json!(next);
        if clear_reason {
            row["reason"] = Value::Null;
        } else if let Some(reason) = reason {
            row["reason"] = json!(reason);
        }
        Ok(job.output.clone())
    }
}
