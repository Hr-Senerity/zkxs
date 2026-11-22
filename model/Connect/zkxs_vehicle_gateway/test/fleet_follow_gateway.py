"""Exercise timed moving references through actual HTTPS gateway and executor."""
import time
import uuid

from live_gateway import eventually


def exercise(c, identity, args, sim, provision):
    sim.cancel_can_finish=True
    def token(name, role):
        p=provision(identity,name,role,args.port)
        return c.request('POST','/pair',200,{k:p[k] for k in ('vehicle_id','terminal_id','pairing_code')})['access_token']
    pub=token('fleet-publisher','observer')
    writer=token('motion-test','operator')
    state=lambda:c.request('GET','/state',200,token=writer)
    s=eventually(lambda: (v if v['capabilities']['fleet_continuous_follow'] and v['safety']['standstill_confirmed']
        and v['localization']['ready'] else None) if (v:=state()) else None)
    binding=s['localization']['binding']
    ctx=dict(fleet_session_id='test-fleet',leader_epoch='1',reference_version='1',registration_revision='2')
    snap=dict(fleet_session_id='test-fleet',leader_epoch='1',revision='1',view=dict(reference_version='1',
        members=[dict(vehicle_id=args.vehicle,online=True,binding=binding,
            registration=dict(status='VALID',registration_revision='2'))]))
    def upload():
        c.request('PUT','/fleet/view',200,snap,pub)
    def op(revision,**extra):
        return dict(vehicle_id=args.vehicle,request_id=str(uuid.uuid4()),expected_revision=revision,**extra)
    upload()
    lease=c.request('POST','/control/leases',201,op(s['control']['revision']),writer)
    fields={k:lease[k] for k in ('lease_id','lease_epoch')}
    lease_path='/control/leases/'+lease['lease_id']
    def ref(seq,x=.6,revision=None,**extra):
        return op(revision or lease['control_revision'],binding=binding,fleet_context=ctx,reference_seq=str(seq),
            goal=dict(x_m=x,y_m=.3,yaw_rad=.15),ttl_ms=600,expires_at_unix_ms=str(int(time.time()*1000)+570),
            **fields,**extra)
    time.sleep(.13)
    start=ref(1,type='continuous_follow')
    assert c.request('POST','/tasks',409,dict(start,expires_at_unix_ms='1'),writer)['error']['code']=='STALE_REFERENCE'
    accepted=c.request('POST','/tasks',202,start,writer)['task']
    assert accepted['type']=='continuous_follow' and accepted['reference_seq']=='1'
    path='/tasks/'+accepted['task_id']
    for seq in range(2,7):
        time.sleep(.09)
        v=c.request('POST',path+'/reference',200,ref(seq,.6+.1*seq),writer)['task']
        assert v['reference_seq']==str(seq)
    assert len(sim.goals)==1
    print('PASS gateway accepts timed references and forwards updates without relaunching Nav2',flush=True)
    def task():
        return c.request('GET',path,200,token=writer)['task']
    blocked=eventually(lambda: (v if v['status']=='BLOCKED' and v['reason']=='REFERENCE_EXPIRED' else None)
        if (v:=task()) else None)
    eventually(sim.locked)
    c.request('POST',path+'/reference',409,ref(7),writer)
    upload()
    c.request('POST',lease_path+'/renew',200,op(lease['control_revision'],**fields),writer)
    ready=eventually(lambda: v if (v:=task())['resume_allowed'] else None)
    resumed=c.request('POST',path+'/resume',202,ref(8,revision=ready['revision']),writer)['task']
    assert resumed['task_id']==blocked['task_id'] and int(resumed['execution_epoch'])>int(blocked['execution_epoch'])
    c.request('POST',lease_path+'/release',200,op(lease['control_revision'],**fields),writer)
    eventually(lambda: task()['status']=='BLOCKED')
    eventually(sim.locked)
    print('PASS expired reference stops and blocks, explicit resume only, lease loss locks speed',flush=True)
