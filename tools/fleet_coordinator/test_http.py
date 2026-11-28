"""Exercise two native HTTP clients against an isolated real coordinator binary."""
import argparse
import base64
from concurrent.futures import ThreadPoolExecutor
import json
import math
from pathlib import Path
import random
import secrets
import struct
import subprocess
import tempfile
import time
import urllib.error
import urllib.request
import zlib


def pose(x=0, y=0, yaw=0):
    return {"x_m": x, "y_m": y, "yaw_rad": yaw}


def binding(name, epoch="1"):
    return {"kind": "localization_session", "frame_id": "map",
            "localization_session_id": name, "coordinate_epoch": epoch}


def preview(name, bind, origin, kind="feature"):
    w, h = 84, 72
    data = []
    for y in range(h):
        for x in range(w):
            wall = (16 <= x <= 19 and 8 <= y <= 60
                    or 17 <= x <= 66 and 8 <= y <= 10
                    or 23 <= x <= 62 and 34 <= y <= 36
                    or 43 <= x <= 45 and 33 <= y <= 52
                    or (x-62)**2 + (y-53)**2 <= 12)
            data.append(0 if wall else 254)
    if kind == "symmetric":
        data = [0 if min(abs(i % w-18),abs(i % w-65)) <= 1 or min(abs(i//w-14),abs(i//w-57)) <= 1 else 254 for i in range(w*h)]
    if kind == "empty":
        data = [205] * (w*h)
    raw = b"".join(b"\0" + bytes(data[i:i+w]) for i in range(0,len(data),w))
    def chunk(name, content):
        return struct.pack(">I",len(content)) + name + content + struct.pack(">I", zlib.crc32(name+content))
    png = (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR",struct.pack(">IIBBBBB",w,h,8,0,0,0,0))
           + chunk(b"IDAT",zlib.compress(raw)) + chunk(b"IEND",b""))
    return {"vehicle_id":name,"binding":bind,"grid_revision":"1","width_px":w,"height_px":h,
            "resolution_m":0.1,"origin":origin,"encoding":"occupancy_png8","png_base64":base64.b64encode(png).decode()}


class Harness:
    def __init__(self, exe, directory, **config):
        self.exe = exe
        self.dir = Path(directory)
        self.reader, self.writer = secrets.token_hex(32), secrets.token_hex(32)
        self.opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
        self.epoch = "1"
        self.config = self.dir / "config.json"
        self.config.write_text(json.dumps({"listen":"127.0.0.1:0","state_dir":str(self.dir / "ledger"),
             "fleet_session_id":"review","reader_token":self.reader,"writer_token":self.writer,
             **config}), encoding="utf8")
        self.start()

    def start(self):
        self.p = subprocess.Popen([self.exe,self.config],stdout=subprocess.DEVNULL,stderr=subprocess.PIPE,text=True)
        banner = self.p.stderr.readline().strip()
        if "listening on " not in banner:
            raise RuntimeError(banner)
        self.url = "http://" + banner.split()[-1] + "/fleet/v1"

    def stop(self):
        self.p.terminate()
        self.p.wait(timeout=8)
        self.p.stderr.close()

    def call(self,path,body=None,*,token=None,expect=200,headers=None):
        data=None if body is None else json.dumps(body).encode()
        request=urllib.request.Request(self.url+path,data=data,headers={
            "Authorization":"Bearer " + (token or self.reader), "Content-Type":"application/json",**(headers or {})})
        try:
            reply=self.opener.open(request,timeout=12)
        except urllib.error.HTTPError as error:
            reply=error
        with reply:
            raw=reply.read()
            assert reply.status==expect,(path,reply.status,raw[:350])
            self.response_bytes=len(raw)
            return json.loads(raw) if raw else None, reply.headers.get("ETag")

    def post(self,path,body,**opts):
        return self.call(path,{"leader_epoch":self.epoch,**body},token=opts.pop("token",self.writer),**opts)[0]

    def member(self,v,grid=None,**kw):
        return self.post("/members",{"vehicle_id":v,"online":True,"binding":binding(v),"pose":pose(),
                         "pose_age_ms":2,"pose_seq":"1",**({"grid":grid} if grid else {}),**kw})

    def register(self,v,via="A",*,token=None,expect=200,**kw):
        return self.post("/registrations",{"vehicle_id":v,"via_vehicle_id":via,"binding":binding(v),
                         "reference_version":"1",**kw},token=token or self.writer,expect=expect)


def automatic_admission(h):
    assert h.call("/roster")[0] == dict(vehicle_ids=None, fleet_session_id="review",
                                        leader_epoch="1", role="reader")
    h.post("/roster", {"vehicle_ids":["A","B","C","D"]},token=h.reader,expect=403)
    h.post("/roster", {"vehicle_ids":["A","A"]},expect=400)
    h.post("/roster", {"vehicle_ids":["A","B","C","D"]})
    h.post("/members",{"vehicle_id":"unlisted","online":True,"binding":binding("unknown")},expect=403)
    assert h.member("A")["registration"]["status"]=="PENDING"
    assert h.call("/snapshot")[0]["view"]["anchor_vehicle_id"] is None
    anchor = dict(kind="saved_map",frame_id="map",map_id="yard",version="v1",coordinate_epoch="1")
    assert h.member("A",preview("A",anchor,pose()),binding=anchor,map_digest="a"*64)["registration"]["status"]=="VALID"
    assert h.member("B")["registration"]["status"]=="PENDING"
    b = preview("B",binding("B"),pose(-2,-3,-math.pi/2))
    reg = h.member("B",b)["registration"]
    t = reg["transform"]
    assert reg["status"]=="VALID" and math.hypot(t["x_m"]+3,t["y_m"]-2)<.25,reg
    assert abs(t["yaw_rad"]-math.pi/2)<.08
    assert h.member("B",b,pose_seq="2")["registration"]==reg
    assert h.member("C",binding=anchor,map_digest="a"*64)["registration"]["status"]=="PENDING"
    same = h.member("C",preview("C",anchor,pose()),binding=anchor,map_digest="a"*64)["registration"]
    assert same["quality"]["method"]=="archive_identity" and same["transform"]==pose()
    empty = preview("D",binding("D"),pose(),"empty")
    rejected = h.member("D",empty)["registration"]
    assert rejected["transform"] is None and rejected["reason"]=="INSUFFICIENT_GEOMETRY",rejected
    assert rejected["diagnostics"]["candidates"] == []
    assert h.member("D",empty,pose_seq="2")["registration"]==rejected
    h.member("A",online=False)
    without_diagnostics={key: value for key, value in reg.items() if key != "diagnostics"}
    assert h.member("B",online=False)["registration"]==without_diagnostics
    h.stop()
    h.start()
    assert h.call("/roster")[0]["vehicle_ids"]==["A","B","C","D"]
    assert h.member("B",b)["registration"]==without_diagnostics
    new = binding("B","2")
    rebound = h.member("B",preview("B",new,pose(1,2,.2)),binding=new)["registration"]
    assert rebound["status"]=="VALID" and rebound != reg
    assert h.call("/snapshot")[0]["view"]["anchor_vehicle_id"]=="A"
    h.post("/roster", {"vehicle_ids":["A","C","D"]})
    assert all(v["vehicle_id"]!="B" for v in h.call("/snapshot")[0]["view"]["members"])
    h.call("/grids/B?revision=1",expect=404)
    h.post("/members",{"vehicle_id":"B","online":True,"binding":new},expect=403)
    h.post("/roster", {"vehicle_ids":["C","D"]})
    snapshot = h.call("/snapshot?layers=refs")[0]["view"]
    assert snapshot["anchor_vehicle_id"]=="A" and snapshot["reference_grid"] is None
    assert [v["vehicle_id"] for v in snapshot["members"]]==["C","D"]
    assert snapshot["reference_grid_ref"]==dict(vehicle_id="A",binding=anchor,grid_revision="1")
    reference, etag = h.call("/reference/grid?revision=1")
    assert reference == preview("A",anchor,pose())
    assert h.call("/snapshot")[0]["view"]["reference_grid"]==reference
    h.call("/reference/grid?revision=1",expect=304,headers={"If-None-Match":etag})
    h.call("/grids/A?revision=1",expect=404)
    print("PASS automatic anchor, same archive, independent SE(2), rejected geometry, restart/rebind and roster projection")


def run(h):
    a=preview("A",binding("A"),pose())
    # Same occupied structure in distinct map frames: T_fleet_from_B = (-3,2,+90deg).
    b=preview("B",binding("B"),pose(-2,-3,-math.pi/2))
    assert h.member("A",a)["registration"]["status"]=="VALID"
    assert h.member("B",b)["registration"]["status"]=="PENDING"
    h.post("/members",{"vehicle_id":"bad"},token=h.reader,expect=403)
    with ThreadPoolExecutor(max_workers=2) as pool:
        matched=list(pool.map(lambda _:h.register("B"),range(2)))
    reg=matched[0]["registration"]
    assert reg["status"]=="VALID",reg
    assert reg["registration_revision"]==matched[1]["registration"]["registration_revision"]
    loc=reg["transform"]
    assert math.hypot(loc["x_m"]+3,loc["y_m"]-2)<0.25 and abs(loc["yaw_rad"]-math.pi/2)<0.08, loc
    print("PASS two requests, one spatial registration and correct nonzero SE(2)",reg["quality"])
    snap,etag=h.call("/snapshot?layers=refs")
    assert snap["view"]["members"][0]["grid"] is None
    h.call("/snapshot?layers=refs",headers={"If-None-Match":etag},expect=304)
    layer,gridtag=h.call("/grids/B?revision=1")
    assert layer==b
    h.call("/grids/B?revision=1",headers={"If-None-Match":gridtag},expect=304)
    old_mtime=(h.dir/"ledger"/"session.json").stat().st_mtime_ns
    h.member("B")
    assert old_mtime==(h.dir/"ledger"/"session.json").stat().st_mtime_ns
    snap2=h.call("/snapshot?layers=refs")[0]
    assert snap2["view"]["members"][1]["pose_sample_unix_ms"]==snap["view"]["members"][1]["pose_sample_unix_ms"]
    print("PASS conditional reader, per-layer content, no hot ledger write, repeated samples keep age")
    goal={"vehicle_id":"B","binding":binding("B"),"registration_revision":reg["registration_revision"],
          "type":"navigate_through_poses","points":[pose(-3,4,math.pi/2),pose(-3,5,math.pi/2)]}
    prep={"fleet_session_id":"review","reference_version":"1","dispatch_id":"test1","groups":[goal]}
    res=h.post("/dispatch/prepare",prep); row=res["groups"][0]
    assert row["status"]=="READY" and len(row["points"])==2,row
    assert abs(row["points"][0]["x_m"]-2)<.3 and abs(row["points"][1]["x_m"]-3)<.3 and abs(row["points"][0]["yaw_rad"])<.1
    assert h.post("/dispatch/prepare",prep)==res
    print("PASS duplicate prepare uses stable vehicle request ID; order, position and yaw preserved")
    def group(kind, did, **kw):
        return h.post("/dispatch/prepare",{**prep,"dispatch_id":did,"groups":[{**goal,"type":kind,**kw}]})["groups"][0]
    slots=group("navigate_to_pose","slot",points=[pose(-3,2,math.pi/2)],slot=pose(1,0))
    assert abs(slots["points"][0]["x_m"]-1)<.3 and abs(slots["points"][0]["y_m"])<.3
    parallel=group("follow_path","parallel",points=[pose(-3,2,math.pi/2),pose(-3,4,math.pi/2)],parallel_offset_m=1)
    assert abs(parallel["points"][0]["y_m"]-1)<.3
    print("PASS heading-relative slots and tangent-relative parallel path offset")
    anchor=h.member("A",pose=pose(-3,2,math.pi/2),pose_seq="20")["registration"]
    leader={"vehicle_id":"A","binding":binding("A"),"registration_revision":anchor["registration_revision"]}
    follower={**{k:goal[k] for k in ("vehicle_id","registration_revision","binding")},"slot":pose(1,0)}
    def follow(**kw):
        return {"fleet_session_id":"review","reference_version":"1","stream_id":"s1","start":True,
                "reference_seq":"1","issued_at_unix_ms":str(int(time.time()*1000)),"ttl_ms":600,
                "leader":leader,"followers":[follower],"min_spacing_m":0.8,**kw}
    assert h.post("/references/prepare",follow(),expect=400)["error"]["code"]=="FOLLOW_GUARD_REQUIRED"
    h.member("B",capabilities={"fleet_continuous_follow":True})
    near=follow(followers=[{**follower,"slot":pose()}])
    assert h.post("/references/prepare",near,expect=400)["error"]["code"]=="SLOT_SPACING"
    formed=h.post("/references/prepare",follow())
    cmd=formed["groups"][0]
    assert cmd["operation"]=="start" and isinstance(cmd["expires_at_unix_ms"],str)
    assert cmd["expires_at_unix_ms"]==formed["expires_at_unix_ms"] and abs(cmd["goal"]["x_m"]-1)<.3
    update=follow(start=False,reference_seq="2",followers=[{**follower,"task_id":"waiting-B"}])
    assert h.post("/references/prepare",update)["groups"][0]["operation"]=="reference"
    assert h.post("/references/prepare",update,expect=400)["error"]["code"]=="STALE_REFERENCE"
    poisoned=follow(start=False,reference_seq="3",followers=[{**follower,"task_id":"other-B"}])
    assert h.post("/references/prepare",poisoned,expect=409)["error"]["code"]=="STALE_CONTEXT"
    assert h.post("/references/prepare",{**update,"reference_seq":"4"},expect=400)["error"]["code"]=="FOLLOW_WAIT"
    h.member("A",pose=pose(-3,2,math.pi/2),pose_seq="21")
    recovered=h.post("/references/prepare",follow(stream_id="s2",resume=True,followers=[{**follower,"task_id":"waiting-B"}]))
    assert recovered["groups"][0]["operation"]=="resume"
    time.sleep(.62)
    assert h.post("/references/prepare",{**update,"stream_id":"s2"},expect=400)["error"]["code"]=="FOLLOW_WAIT"
    print("PASS guarded follow start/update/explicit resume, sequence, absolute deadline and whole-group rearming")
    task={"dispatch_id":"test1","vehicle_id":"B","request_id":row["request_id"],"task_id":"tB"}
    h.post("/dispatch/feedback",{**task,"status":"ACCEPTED"})
    h.post("/dispatch/feedback",{**task,"status":"SUCCEEDED"})
    h.post("/dispatch/feedback",{**task,"status":"RUNNING"},expect=409)
    h.member("A",online=False)
    h.member("C",preview("C",binding("C"),b["origin"]))
    regc=h.register("C",via="B",initial=pose())["registration"]
    assert regc["status"]=="VALID",regc
    tc=regc["transform"]
    assert math.hypot(tc["x_m"]-loc["x_m"],tc["y_m"]-loc["y_m"])<.1
    assert abs(tc["yaw_rad"]-loc["yaw_rad"])<.04
    h.member("D",preview("D",binding("D"),pose(),"empty"))
    assert h.register("D",via="B",initial=pose())["registration"]["status"]=="PENDING"
    # The two asymmetric maps geometrically match; explicitly wrong prior has zero common known area.
    h.member("E",preview("E",binding("E"),pose()))
    nonoverlap=h.register("E",via="B",initial=pose(500,500))["registration"]
    assert nonoverlap["status"]=="PENDING" and nonoverlap["reason"]=="LOW_OVERLAP_OR_SCORE"
    assert nonoverlap["transform"] is None
    denied=nonoverlap["diagnostics"]["candidates"][0]
    assert denied["confirmable"] is False
    request=candidate_request(nonoverlap,denied)
    assert h.post("/registrations/confirm",request,expect=409)["error"]["code"]=="CANDIDATE_RECHECK_FAILED"
    assert registration_from_refs(h,"E")==nonoverlap
    print("PASS A offline, C via B; no usable geometry and nonoverlapping prior stay pending")
    replacement=secrets.token_hex(32)
    h.post("/handover",{"new_writer_token":replacement})
    h.post("/members",{"vehicle_id":"B"},expect=401)
    h.writer=replacement
    h.post("/members",{"vehicle_id":"B"},expect=409)
    h.epoch="2"
    assert h.post("/dispatch/prepare",{**prep,"dispatch_id":"fence"},expect=409)["error"]["code"]=="FENCED"
    after_handover=h.call("/snapshot?layers=refs")[0]
    acks=[{"vehicle_id":m["vehicle_id"],"leader_epoch":"2","fleet_session_id":"review","revision":after_handover["revision"]}
          for m in after_handover["view"]["members"]]
    assert h.post("/handover/confirm",{"acknowledgements":acks})["waiting_for"]==[]
    old=h.call("/snapshot")[0]
    h.stop();h.start()
    new=h.call("/snapshot")[0]
    assert int(new["revision"])>int(old["revision"]) and new["leader_epoch"]=="2"
    assert all(not m["online"] for m in new["view"]["members"])
    assert old["view"]["members"][1]["registration"]==new["view"]["members"][1]["registration"]
    assert h.call("/dispatch/test1")[0]["groups"][0]["status"]=="SUCCEEDED"
    h.member("B",binding=binding("B","2"))
    states={m["vehicle_id"]:m for m in h.call("/snapshot")[0]["view"]["members"]}
    assert states["B"]["registration"]["status"]!="VALID" and states["C"]["registration"]["status"]=="STALE"
    late={"vehicle_id":"B","online":True,"binding":binding("B"),"pose":None}
    assert h.post("/members",late,expect=409)["error"]["code"]=="STALE_CONTEXT"
    paused=h.member("A",binding=None)
    assert paused["binding"] is None and paused["registration"]["transform"] is None
    assert h.member("A")["registration"]["status"]=="VALID"
    print("PASS leader fencing, durable registrations/receipt, restart never resurrects live peers, dependent invalidation")


def dispatch_feedback_reasons(h):
    a = binding("A")
    member = h.member("A", preview("A", a, pose()))
    group = {"vehicle_id": "A", "binding": a, "registration_revision": member["registration"]["registration_revision"],
             "type": "navigate_to_pose", "points": [pose(1, 2)]}
    prepare = {"fleet_session_id": "review", "reference_version": "1", "groups": [group]}

    def prepare_task(name):
        request = {**prepare, "dispatch_id": name}
        row = h.post("/dispatch/prepare", request)["groups"][0]
        assert row["status"] == "READY", row
        return request, {"dispatch_id": name, "vehicle_id": "A", "request_id": row["request_id"], "task_id": name}

    success_prepare, success = prepare_task("success")
    _, failure = prepare_task("failure")
    _, legacy = prepare_task("legacy")

    def feedback(task, status, **reason):
        return h.post("/dispatch/feedback", {**task, "status": status, **reason})["groups"][0]

    assert feedback(success, "UNKNOWN", reason="OFFLINE")["reason"] == "OFFLINE"
    assert feedback(success, "UNKNOWN")["reason"] == "OFFLINE"
    assert feedback(success, "SUCCEEDED")["reason"] is None
    assert feedback(success, "SUCCEEDED", reason="OFFLINE")["reason"] is None
    assert feedback(failure, "UNKNOWN", reason="OFFLINE")["reason"] == "OFFLINE"
    assert feedback(failure, "RUNNING", reason=None)["reason"] is None
    assert feedback(failure, "FAILED", reason="UPSTREAM_FAILED")["reason"] == "UPSTREAM_FAILED"
    assert feedback(failure, "FAILED", reason=None)["reason"] == "UPSTREAM_FAILED"
    assert feedback(failure, "FAILED")["reason"] == "UPSTREAM_FAILED"
    assert feedback(legacy, "SUCCEEDED")["reason"] is None

    h.stop()
    ledger_path = h.dir / "ledger" / "session.json"
    ledger = json.loads(ledger_path.read_text(encoding="utf8"))
    rows = {name: job["output"]["groups"][0] for name, job in ledger["jobs"].items()}
    assert rows["success"]["reason"] is None and rows["failure"]["reason"] == "UPSTREAM_FAILED"
    # Emulate a successful row written by the old coordinator, only in this isolated ledger.
    rows["legacy"]["reason"] = "OFFLINE"
    ledger_path.write_text(json.dumps(ledger), encoding="utf8")
    h.start()

    def read(name):
        return h.call("/dispatch/" + name)[0]["groups"][0]

    assert read("success") == h.post("/dispatch/prepare", success_prepare)["groups"][0]
    assert read("success")["reason"] is None
    assert read("failure")["reason"] == "UPSTREAM_FAILED"
    repaired = read("legacy")
    assert repaired["status"] == "SUCCEEDED" and repaired["task_id"] == "legacy" and repaired["reason"] is None
    assert json.loads(ledger_path.read_text(encoding="utf8"))["jobs"]["legacy"]["output"]["groups"][0] == repaired
    print("PASS dispatch reason transitions, repeats, preserved failure, legacy repair and HTTP read/replay after restart")


def ambiguity_and_digest(h):
    h.member("A",preview("A",binding("A"),pose(),"symmetric"))
    h.member("B",preview("B",binding("B"),pose(),"symmetric"))
    reg=h.register("B")["registration"]
    assert reg["status"]=="PENDING" and reg["reason"]=="AMBIGUOUS_MATCH",reg
    assert h.register("B")["registration"]==reg
    h.register("B",token=h.reader,expect=403)
    assert registration_from_refs(h,"B")==reg
    diagnostic=reg["diagnostics"]
    view=h.call("/snapshot?layers=refs")[0]["view"]
    assert diagnostic["registration_revision"]==reg["registration_revision"]
    assert diagnostic["reference_version"]==view["reference_version"]
    assert diagnostic["source"]==dict(vehicle_id="B",binding=binding("B"),grid_revision="1")
    assert diagnostic["via"]==dict(vehicle_id="A",binding=binding("A"),grid_revision="1")
    candidates=diagnostic["candidates"]
    assert len(candidates)>=2 and candidates[0]["angle_delta_deg"]==0
    assert any(candidate["angle_delta_deg"]>15 for candidate in candidates[1:])
    assert all(set(candidate)=={"scored_direction","score","known_overlap","angle_delta_deg",
                                "candidate_id","preview_transform","confirmable"}
               for candidate in candidates)
    assert len({candidate["candidate_id"] for candidate in candidates})==len(candidates)
    newer=dict(preview("A",binding("A"),pose(),"symmetric"),grid_revision="2")
    h.member("A",newer)
    assert "diagnostics" not in registration_from_refs(h,"B")
    sb={"kind":"saved_map","frame_id":"map","map_id":"hall","version":"v1","coordinate_epoch":"9"}
    # A prior on the same symmetric map selects one bounded, overlapping local basin.
    unique=h.register("B",initial=pose())["registration"]
    assert unique["status"]=="VALID"
    assert unique["diagnostics"]["via"]["grid_revision"]=="2"
    assert [row["angle_delta_deg"] for row in unique["diagnostics"]["candidates"]]==[0]
    h.member("C",preview("C",sb,pose(),"symmetric"),binding=sb,map_digest="a"*64)
    assert h.register("C",binding=sb,initial=pose())["registration"]["status"]=="VALID"
    h.member("D",binding=sb,map_digest="a"*64)
    reg=h.register("D",via="C",binding=sb)["registration"]
    assert reg["status"]=="VALID" and reg["quality"]["method"]=="archive_identity",reg
    assert "diagnostics" not in reg
    src=next(m for m in h.call("/snapshot?layers=refs")[0]["view"]["members"] if m["vehicle_id"]=="C")
    cmd={"vehicle_id":"C","binding":sb,"reference_version":"1","registration_revision":src["registration"]["registration_revision"],"reason":"DRIFT_CONFIRMED"}
    assert h.post("/registrations/invalidate",cmd)["registration"]["status"]=="STALE"
    h.post("/registrations/invalidate",cmd,expect=409)
    assert next(m for m in h.call("/snapshot?layers=refs")[0]["view"]["members"] if m["vehicle_id"]=="D")["registration"]["status"]=="STALE"
    rec=h.register("C",via="B",binding=sb,initial=pose())["registration"]
    assert rec["status"]=="VALID" and "score" in rec["quality"]
    next_binding=binding("B","2")
    h.member("B",preview("B",next_binding,pose(),"symmetric"),binding=next_binding)
    assert "diagnostics" not in registration_from_refs(h,"B")
    h.register("B",expect=409)
    print("PASS ambiguity diagnostics, reader access, stale grids/bindings, unique manual match and archive identity")


def registration_from_refs(h, vehicle):
    view=h.call("/snapshot?layers=refs")[0]["view"]
    return next(member["registration"] for member in view["members"] if member["vehicle_id"]==vehicle)


def candidate_request(registration, candidate):
    diagnostics=registration["diagnostics"]
    return dict(fleet_session_id="review",vehicle_id=diagnostics["source"]["vehicle_id"],
                candidate_id=candidate["candidate_id"],registration_revision=diagnostics["registration_revision"],
                reference_version=diagnostics["reference_version"],source=diagnostics["source"],via=diagnostics["via"])


def frozen_anchor_diagnostics(h):
    h.member("A",preview("A",binding("A"),pose(),"symmetric"))
    h.member("A",online=False,binding=None,pose=None)
    registration=h.member("B",preview("B",binding("B"),pose(),"symmetric"))["registration"]
    assert registration["reason"]=="AMBIGUOUS_MATCH" and registration["transform"] is None
    assert registration_from_refs(h,"B")==registration
    view=h.call("/snapshot?layers=refs")[0]["view"]
    assert registration["diagnostics"]["via"]==dict(view["reference_grid_ref"],reference_snapshot=True)
    candidate=registration["diagnostics"]["candidates"][0]
    assert candidate["confirmable"]
    request=candidate_request(registration,candidate)
    wrong_via=dict(view["reference_grid_ref"])
    assert h.post("/registrations/confirm",dict(request,via=wrong_via),expect=409)["error"]["code"]=="STALE_CONTEXT"
    assert registration_from_refs(h,"B")==registration
    assert h.post("/registrations/confirm",request)["registration"]["status"]=="VALID"
    print("PASS diagnostic and confirmation use the frozen anchor grid while the anchor is offline")


def archive_revocation(h):
    archived = {"kind": "saved_map", "frame_id": "map", "map_id": "hall",
                "version": "v1", "coordinate_epoch": "9"}
    digest = "a" * 64

    def update(name, bind=archived, **fields):
        return h.member(name, binding=bind, **fields)["registration"]

    def states():
        return {m["vehicle_id"]: m["registration"] for m in h.call("/snapshot?layers=refs")[0]["view"]["members"]}

    def rejected(name, bind, **fields):
        reply = h.post("/members", {"vehicle_id": name, "online": True, "binding": bind,
                                   "pose": None, **fields}, expect=409)
        assert reply["error"]["code"] == "STALE_CONTEXT"

    h.member("A", preview("A", archived, pose()), binding=archived, map_digest=digest)
    h.member("B", preview("B", archived, pose()), binding=archived, map_digest=digest)
    b = h.register("B", binding=archived)["registration"]
    assert b["quality"]["method"] == "archive_identity" and b["transform"] == pose(), b
    h.member("C", preview("C", binding("C"), pose()))
    c = h.register("C", initial=pose())["registration"]
    assert c["status"] == "VALID" and "score" in c["quality"], c
    c_offline = {key: value for key, value in c.items() if key != "diagnostics"}
    h.member("D", preview("D", binding("D"), pose()))
    assert h.register("D", via="B", initial=pose())["registration"]["status"] == "VALID"

    assert update("B", pose=None) == b
    assert update("B", map_digest=None, pose_age_ms=501) == b
    assert update("B", map_digest=digest) == b
    stale = update("B", map_digest_revoked=True, pose=None)
    assert stale["reason"] == "ARCHIVE_EVIDENCE_REVOKED" and stale["transform"] is None
    assert states()["D"]["reason"] == "REFERENCE_CHANGED" and states()["C"] == c
    assert update("B", map_digest_revoked=True) == stale
    rejected("B", archived, map_digest=digest)
    h.stop()
    h.start()
    assert states()["B"] == stale and states()["C"] == c_offline
    rejected("B", archived, map_digest=digest)

    next_binding = {**archived, "coordinate_epoch": "10"}
    rejected("B", next_binding, map_digest_revoked=True)
    update("B", next_binding, map_digest=digest)
    rejected("B", archived, map_digest_revoked=True)
    update("A", map_digest=digest)
    new_b = h.register("B", binding=next_binding)["registration"]
    assert new_b["quality"]["method"] == "archive_identity"
    anchor = update("A", map_digest_revoked=True)
    assert anchor["status"] == "VALID" and anchor["quality"]["method"] == "first_map"
    assert states()["B"]["reason"] == "ARCHIVE_EVIDENCE_REVOKED" and states()["C"] == c_offline
    h.post("/registrations/invalidate", {"vehicle_id": "A", "binding": archived,
          "reference_version": "1", "registration_revision": anchor["registration_revision"],
          "reason": "DRIFT_CONFIRMED"})
    update("E", map_digest=digest)
    result = h.post("/registrations", {"vehicle_id": "E", "via_vehicle_id": "A",
                                      "binding": archived, "reference_version": "1"}, expect=409)
    assert result["error"]["code"] == "NOT_READY"
    print("PASS same-archive A/B, omission and null, member and anchor revocation, dependent-only invalidation, replay and restart")


def verify_bandwidth(h):
    # Deterministic synthetic occupancy load. This measures wire sizes, not a real LiDAR site's occupancy entropy.
    for name in ("A","B"):
        grid=preview(name,binding(name),pose())
        width=height=500
        rng=random.Random(name)
        pixels=bytes(rng.choices([0,205,254],weights=[0.14,0.55,0.31],k=width*height))
        def chunk(kind,payload):
            return struct.pack(">I",len(payload))+kind+payload+struct.pack(">I",zlib.crc32(kind+payload))
        rows=b"".join(b"\0"+pixels[i:i+width] for i in range(0,len(pixels),width))
        png=(b"\x89PNG\r\n\x1a\n"+chunk(b"IHDR",struct.pack(">IIBBBBB",width,height,8,0,0,0,0))+
             chunk(b"IDAT",zlib.compress(rows))+chunk(b"IEND",b""))
        grid.update(width_px=width,height_px=height,png_base64=base64.b64encode(png).decode())
        h.member(name,grid)
    h.call("/snapshot")
    full=h.response_bytes
    _,etag=h.call("/snapshot?layers=refs")
    refs=h.response_bytes
    assert refs<full/10
    h.call("/snapshot?layers=refs",headers={"If-None-Match":etag},expect=304)
    print(f"PASS 2 x 500x500 synthetic grids: full={full} B refs={refs} B unchanged={h.response_bytes} B (HTTP bodies)")


def managed_stdio(exe, directory):
    def start(config):
        process = subprocess.Popen([exe, "--managed-stdio"], stdin=subprocess.PIPE,
                                   stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        process.stdin.write(json.dumps(config) + "\n")
        process.stdin.flush()
        return process

    config = dict(listen="127.0.0.1:0", state_dir=str(Path(directory) / "ledger"),
                  fleet_session_id="private", reader_token=secrets.token_hex(32),
                  writer_token=secrets.token_hex(32), auto_register=True)
    process = start(dict(config, listen="0.0.0.0:0"))
    assert process.communicate(timeout=5)[0]=="" and process.returncode!=0
    previous = config["writer_token"]
    for epoch in ("1","2"):
        with start(config) as process:
            line = process.stdout.readline()
            port = json.loads(line)["port"]
            assert 1 <= port <= 65535
            def roster(token):
                request = urllib.request.Request(f"http://127.0.0.1:{port}/fleet/v1/roster",
                                                headers={"Authorization":"Bearer " + token})
                return json.load(urllib.request.urlopen(request, timeout=5))
            assert roster(config["writer_token"]) == dict(role="writer", leader_epoch=epoch,
                                                          fleet_session_id="private", vehicle_ids=None)
            if epoch == "2":
                try:
                    roster(previous)
                except urllib.error.HTTPError as error:
                    assert error.code==401
                else:
                    raise AssertionError("Former managed credential survived restart")
            process.stdin.close()
            assert process.wait(timeout=5)==0
        config["writer_token"] = secrets.token_hex(32)
    print("PASS managed stdin startup, loopback restriction, credential renewal and EOF teardown")


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("exe",type=Path)
    args=parser.parse_args()
    with tempfile.TemporaryDirectory() as tmp:
        h=Harness(args.exe.resolve(),tmp)
        try:
            run(h)
        finally:
            h.stop()
    with tempfile.TemporaryDirectory() as tmp:
        h=Harness(args.exe.resolve(),tmp)
        try:
            dispatch_feedback_reasons(h)
        finally:
            h.stop()
    with tempfile.TemporaryDirectory() as tmp:
        h=Harness(args.exe.resolve(),tmp)
        try:
            ambiguity_and_digest(h)
        finally:
            h.stop()
    with tempfile.TemporaryDirectory() as tmp:
        h=Harness(args.exe.resolve(),tmp)
        try:
            archive_revocation(h)
        finally:
            h.stop()
    with tempfile.TemporaryDirectory() as tmp:
        h=Harness(args.exe.resolve(),tmp)
        try:
            verify_bandwidth(h)
        finally:
            h.stop()
    with tempfile.TemporaryDirectory() as tmp:
        h=Harness(args.exe.resolve(),tmp,auto_register=True)
        try:
            automatic_admission(h)
        finally:
            h.stop()
    with tempfile.TemporaryDirectory() as tmp:
        managed_stdio(args.exe.resolve(),tmp)
    with tempfile.TemporaryDirectory() as tmp:
        h=Harness(args.exe.resolve(),tmp,auto_register=True)
        try:
            frozen_anchor_diagnostics(h)
        finally:
            h.stop()
