# Fleet coordinator

This application-side service runs as a single authoritative writer for one fleet session. Its ledger stores a fixed reference map, per-vehicle SE(2) registrations, task preparations and receipts. Vehicles keep their independent ROS maps. The service receives authenticated vehicle observations through a trusted upstream operator and returns per-vehicle goals for authorized gateway clients to submit. It does not own vehicle credentials or acquire vehicle control leases.

## Run

Build with a stable Rust toolchain supporting `File::try_lock` (Rust 1.89 or later, including the dependency lockfile's requirements).

```sh
cargo build --release --locked
zkxs-fleet-coordinator /path/to/config.json
```

Configure one authority on the designated host. Protect both the configuration and state directory with OS user access controls. Generate independent reader and writer bearer secrets with at least 32 random characters each. Example configuration entries:

```json
{
  "listen": "127.0.0.1:18495",
  "state_dir": "fleet-state",
  "fleet_session_id": "yard-review",
  "reader_token": "<replace with random read credential>",
  "writer_token": "<replace with independent random write credential>"
}
```

Absolute state and certificate paths are recommended when launching from an App. An HTTP loopback endpoint is suitable for a trusted colocated native client, including an operator-provisioned secure tunnel. For a LAN listener supply `tls_cert_pem` (PEM chain) and `tls_key_pem` (private key). Configure readers and writers to trust that CA or the specific deployment's pinned leaf certificate. A browser page cannot call mutations via cookies or an Origin-bearing request. Do not distribute the writer secret to read-only clients. A persisted ledger remains the authority for the writer hash after a handover.

## Operation

1. The writer posts actual membership, map bindings, motion samples and map grids to `/members`. The first available bound map becomes the reference frame with identity transform. The service stores the first grid in that reference for subsequent use. If the vehicle disconnects before publishing its first grid, additional map registrations wait for usable evidence.
2. Submit a registration against any verified member, or the preserved original anchor. For a verified copy of the exact same saved map, use the actual content digest of the coordinate artifact plus archive ID and version. For independent maps the service decodes the gateway's occupancy PNG, considers occupied and known free cells, searches planar rotation/translation candidates, refines the candidates, and rejects low overlap, sparse geometry or competing solutions. An optional manual initial pose bounds the search. Initial estimates with no overlapping evidence remain pending. Registration results include quality and the via-member dependency. The initial overlap and score thresholds in `src/grid.rs` are conservative fixture-tested defaults, subject to validation on site data.
3. Readers fetch `/snapshot?layers=refs` with ETag. Cache verified layer images independently via `/grids/{vehicle_id}?revision=...`. Full `/snapshot` is also available for initial synchronization. Periodic telemetry does not rewrite the on-disk ledger. Durable registration and binding mutations are atomic; missed live updates after restart are recovered from vehicles. Process startup invalidates live membership, and reserves a fresh monotonically increasing revision range.
4. Prepare a fleet goal group with `/dispatch/prepare`. Apply each returned local binding, registration revision and `fleet_context` unchanged to its gateway request. A 3-second-stale gateway mirror or a different writer epoch must reject a fleet dispatch. Submit with the real vehicle lease and revision, and report receipt/feedback using the generated permanent request ID. Handle an uncertain request by looking up its existing ID. The coordinator never retransmits a movement by itself.
5. For live formation following, use `/references/prepare` only with fresh leader pose, synchronized clocks and follower gateways advertising a working local timeout watchdog. The returned goals already include the configured follower offsets and local-map heading. The native sender forwards the original timestamp deadline. Stop refreshing all followers on any member rejection, loss of authority, or uncertain start. If networking or the coordinator fails, vehicle watchdogs own stopping. Re-arm via a distinct stream and explicit per-vehicle resume.
6. A handover rotates just the writer credential and epoch on the same authoritative ledger. After rotation, send the new snapshot to every enrolled member’s authenticated relay endpoint and confirm the returned acknowledgements before preparing new fleet work. An unreachable member leaves handover parked. The state directory holds an OS-exclusive lock. Copying a live ledger and launching independent writable services on different hosts is not an election mechanism. Keep one reachable authority, or use an externally fenced, offline move of the intact ledger.

The reference grid may keep growing after the frame is fixed. Invalidating a vehicle's map binding deactivates registrations that depend on it. Loss of an anchor connection alone preserves accepted transforms. A never-observed candidate with no evidence remains unregistered.

## Isolated acceptance

After building, run `python test_http.py target/release/zkxs-fleet-coordinator.exe` on Windows (omit `.exe` on Linux). It starts a fresh process on a private loopback port with temporary credentials and a temporary ledger. It checks conditional map reads, simultaneous registration, geometry ambiguity and manual evidence, follower dependencies, saved map identity, epoch fencing, task conversion, feedback, restart persistence, and the continuous-reference deadline. These tests exercise protocol and geometry against synthetic grids without issuing vehicle commands.

See [the wire contract](wire.md).
