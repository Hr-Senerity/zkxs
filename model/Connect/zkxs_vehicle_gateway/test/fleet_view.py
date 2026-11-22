"""Isolated vehicle gateway: read-only fleet mirroring and fenced dispatch."""
from contextlib import closing
import json
import time
import uuid

from client import Connection
from live_gateway import eventually, stop, wait_https


def exercise(client, identity, args, sim, provision, gateway):
    def credential(terminal, role='observer'):
        ticket = provision(identity, terminal, role, args.port)
        return client.request('POST', '/pair', 200,
            {key:ticket[key] for key in ('vehicle_id','terminal_id','pairing_code')})

    publisher = credential('fleet-publisher')
    radio = credential('radio-reader')
    operator = credential('task-operator', 'operator')
    assert 'fleet:view:publish' in publisher['permissions'] and 'task:write' not in publisher['permissions']
    assert 'fleet:view:read' in radio['permissions'] and 'fleet:view:publish' not in radio['permissions']
    assert 'fleet:view:read' not in operator['permissions']
    pub, reader, writer = (v['access_token'] for v in (publisher, radio, operator))
    uri = '/fleet/view'
    def read(status, tag=None):
        with closing(Connection(client.host, client.port, client.fingerprint)) as conn:
            headers = {'Authorization': 'Bearer '+reader}
            if tag:
                headers['If-None-Match'] = tag
            conn.request('GET','/api/v1'+uri,headers=headers)
            reply = conn.getresponse()
            assert reply.status == status, reply.status
            payload = reply.read()
            return reply.getheader('etag'), json.loads(payload) if payload else None
    state = lambda: client.request('GET','/state',200,token=writer)
    read(204)
    client.request('GET',uri,403,token=writer)
    binding = eventually(lambda: state()['localization']['binding'])
    member = dict(vehicle_id=args.vehicle,online=True,binding=binding,pose=None,grid=None,
                  registration=dict(status='VALID',registration_revision='7'))
    snap = dict(fleet_session_id='test-fleet',leader_epoch='1',revision='4',
                view=dict(reference_version='1',anchor_vehicle_id=args.vehicle,members=[member]))
    client.request('PUT',uri,403,snap,reader)
    client.request('PUT',uri,200,snap,pub)
    tag, data = read(200)
    assert not data['stale'] and data['view'] == snap['view']
    read(304, tag)
    client.request('PUT',uri,409,dict(snap,revision='3'),pub)
    client.request('PUT',uri,409,dict(snap,view=dict(snap['view'],members=[])),pub)
    time.sleep(3.15)
    stale_tag, data = read(200,tag)
    assert data['stale'] and stale_tag != tag and state()['localization']['ready']
    client.request('PUT',uri,200,snap,pub)
    assert not read(200,stale_tag)[1]['stale']
    grid = dict(vehicle_id=args.vehicle, binding=binding,grid_revision='9',width_px=1,height_px=1,
                resolution_m=.1,origin=dict(x_m=0,y_m=0,yaw_rad=0),encoding='occupancy_png8',
                png_base64='iVBORw0KGgoAAAANSUhEUgAAAAEAAAABCAAAAAA6fptVAAAACklEQVR4nGNgAAAAAgABSK+kcQAAAABJRU5ErkJggg==')
    layer_uri = '/fleet/grids/'+args.vehicle
    client.request('PUT',layer_uri,403,grid,reader)
    ref = client.request('PUT',layer_uri,200,grid,pub)
    snap['revision'] = '5'
    member['grid_ref'] = ref
    client.request('PUT',uri,200,snap,pub)
    light = client.request('GET',uri+'?layers=refs',200,token=reader)
    assert light['view']['members'][0]['grid'] is None
    assert light['view']['members'][0]['grid_ref'] == ref
    assert read(200)[1]['view']['members'][0]['grid'] == grid
    assert client.request('GET',layer_uri+'?revision=9',200,token=reader) == grid
    client.request('GET',layer_uri+'?revision=8',404,token=reader)
    client.request('GET',layer_uri+'?revision=9',403,token=writer)
    # A legacy full snapshot and its lightweight representation have the same revision and contents.
    inline = dict(snap,view=dict(snap['view'],members=[dict(member,grid=grid)]))
    client.request('PUT',uri,200,inline,pub)
    print('PASS authorized reads of cached layers and metadata-only projection/heartbeat', flush=True)
    print('PASS read ACL, writer separation, replay fencing, ETag, feed loss, local state and reconnection',flush=True)

    def write(**extra):
        return dict(vehicle_id=args.vehicle,request_id=str(uuid.uuid4()),
                    expected_revision=state()['control']['revision'],**extra)
    lease = client.request('POST','/control/leases',201,write(),writer)
    fields = {k:lease[k] for k in ('lease_id','lease_epoch')}
    ctx = dict(fleet_session_id='test-fleet',leader_epoch='1',reference_version='1',registration_revision='7')
    def submit(binding, context):
        return write(type='navigate_to_pose',binding=binding,fleet_context=context,
                     goal=dict(x_m=.5,y_m=.2,yaw_rad=.3),**fields)
    assert client.request('POST','/tasks',409,submit(binding,dict(ctx,registration_revision='6')),writer)['error']['code']=='STALE_FLEET_CONTEXT'
    bad = dict(binding)
    bad.pop('coordinate_epoch')
    assert client.request('POST','/tasks',409,submit(bad,ctx),writer)['error']['code']=='STALE_FLEET_CONTEXT'
    client.request('POST','/tasks',403,submit(binding,ctx),reader)
    assert 'active_task' in state() and state()['active_task'] is None and not sim.goals
    incoming = submit(binding,ctx)
    result = client.request('POST','/tasks',202,incoming,writer)
    assert client.request('POST','/tasks',202,incoming,writer) == result
    eventually(lambda: len(sim.goals)==1)
    assert sim.goals[0].request.pose.header.frame_id == 'map'
    print('PASS valid registered local goal, exact request replay, stale/epoch/role rejection',flush=True)
    stop(gateway[0])
    gateway[0] = gateway[1]()
    wait_https(client)
    read(204)
    client.request('PUT',uri,409,dict(snap,revision='3'),pub)
    assert client.request('PUT',uri,409,snap,pub)['error']['code'] == 'FLEET_GRID_REQUIRED'
    client.request('PUT',layer_uri,200,grid,pub)
    client.request('PUT',uri,200,snap,pub)
    print('PASS durable fencing after receiver restart',flush=True)
