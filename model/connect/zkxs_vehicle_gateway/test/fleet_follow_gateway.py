"""Exercise timed moving references through actual HTTPS gateway and executor."""
import time
import uuid

from live_gateway import eventually, stop, wait_https


def exercise(c, identity, args, sim, fixture_session, gateway):
    sim.cancel_can_finish=True
    def token(name, role):
        return fixture_session(identity, c, name, role)['access_token']
    local=args.scenario=='private_follow'
    pub=token('fleet-publisher','observer')
    other=token('other-terminal','operator')
    writer=token('motion-test','operator')
    state=lambda:c.request('GET','/state',200,token=writer)
    s=eventually(lambda: (v if v['capabilities']['fleet_continuous_follow'] and v['safety']['standstill_confirmed']
        and v['localization']['ready'] else None) if (v:=state()) else None)
    binding=s['localization']['binding']
    ctx=dict(fleet_session_id='test-fleet',leader_epoch='1',reference_version='1',registration_revision='2')
    if local:
        ctx['fleet_session_id']='motion-test'
        assert not s['capabilities']['fleet_view']
        c.request('GET','/fleet/view',403,token=writer)
    snap=dict(fleet_session_id='test-fleet',leader_epoch='1',revision='1',view=dict(reference_version='1',
        writer_terminal_id='motion-test',
        members=[dict(vehicle_id=args.vehicle,online=True,binding=binding,
            registration=dict(status='VALID',registration_revision='2'))]))
    def upload():
        c.request('PUT','/fleet/view',403 if local else 200,snap,pub)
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
    c.request('POST','/tasks',403,start,pub)
    c.request('POST','/tasks',409,start,other)
    wrong=dict(ctx,fleet_session_id='other-terminal')
    assert c.request('POST','/tasks',409,dict(start,fleet_context=wrong),writer)['error']['code']=='STALE_FLEET_CONTEXT'
    assert c.request('POST','/tasks',409,dict(start,expires_at_unix_ms='1'),writer)['error']['code']=='STALE_REFERENCE'
    # Rejection probes use separate TLS connections. Do not charge their
    # wall time to the lifetime of the first legitimate reference.
    accepted=c.request('POST','/tasks',202,ref(1,type='continuous_follow'),writer)['task']
    assert accepted['type']=='continuous_follow' and accepted['reference_seq']=='1'
    path='/tasks/'+accepted['task_id']
    for seq,key in enumerate(('reference_version','registration_revision','leader_epoch',None,None),2):
        if key:
            c.request('POST',path+'/reference',409,dict(ref(seq),fleet_context=dict(ctx,**{key:'9'})),writer)
        elif seq==5:
            c.request('POST',path+'/reference',409,ref(1),writer)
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
    c.request('POST',lease_path+'/renew',200,op(lease['control_revision'],renew_seq='1',**fields),writer)
    ready=eventually(lambda: v if (v:=task())['resume_allowed'] else None)
    resumed=c.request('POST',path+'/resume',202,ref(8,revision=ready['revision']),writer)['task']
    assert resumed['task_id']==blocked['task_id'] and int(resumed['execution_epoch'])>int(blocked['execution_epoch'])
    c.request('POST',lease_path+'/release',200,op(lease['control_revision'],**fields),writer)
    eventually(lambda: task()['status']=='BLOCKED')
    eventually(sim.locked)
    eventually(lambda: not task()['resume_allowed'])
    c.request('POST',path+'/reference',409,ref(9),writer)
    replacement=c.request('POST','/control/leases',201,op(state()['control']['revision']),writer)
    fields.update({k:replacement[k] for k in fields})
    time.sleep(.15)
    c.request('POST',path+'/resume',409,ref(10,revision=task()['revision']),writer)
    assert not task()['resume_allowed']
    c.request('POST',path+'/cancel',202,op(task()['revision'],**fields),writer)
    eventually(lambda: task()['status']=='CANCELED')
    c.request('POST','/control/leases/'+fields['lease_id']+'/release',200,
              op(state()['control']['revision'],**fields),writer)
    print('PASS lease replacement cannot revive old stream; explicit cancel succeeds',flush=True)
    print('PASS expired reference stops and blocks, explicit resume only, lease loss locks speed',flush=True)
    if not local:
        # A trusted relay changes the control terminal. Neither guessed epoch
        # nor knowing every field of the new public snapshot grants write access.
        snap['view']['writer_terminal_id']='other-terminal'
        snap['revision']='2'
        c.request('PUT','/fleet/view',409,snap,pub)
        snap['leader_epoch']='2'
        upload()
        former=c.request('POST','/control/leases',201,op(state()['control']['revision']),writer)
        fields.update({k:former[k] for k in fields})
        for epoch in ('1','2'):
            ctx['leader_epoch']=epoch
            assert c.request('POST','/tasks',409,ref(11,revision=former['control_revision'],
                type='continuous_follow'),writer)['error']['code']=='STALE_FLEET_CONTEXT'
            assert c.request('POST','/tasks',409,op(former['control_revision'],type='navigate_to_pose',
                binding=binding,fleet_context=ctx,goal=start['goal'],**fields),writer)['error']['code']=='STALE_FLEET_CONTEXT'
        c.request('POST','/control/leases/'+fields['lease_id']+'/release',200,
                  op(former['control_revision'],**fields),writer)
        print('PASS shared takeover rejects previous writer even with new lease and copied context',flush=True)
    writer=other
    if local:
        ctx['fleet_session_id']='other-terminal'
    current=c.request('POST','/control/leases',201,op(state()['control']['revision']),writer)
    fields.update({k:current[k] for k in fields})
    time.sleep(.15)
    accepted=c.request('POST','/tasks',202,ref(1,revision=current['control_revision'],type='continuous_follow'),writer)['task']
    path='/tasks/'+accepted['task_id']
    eventually(lambda: task()['status']=='RUNNING')
    old=ref(2,revision=current['control_revision'])
    sim.binding.coordinate_epoch+=1
    eventually(lambda: state()['localization']['binding']!=binding)
    c.request('POST',path+'/reference',409,old,writer)
    eventually(sim.locked)
    eventually(lambda: task()['status']=='FAILED')
    c.request('POST','/control/leases/'+fields['lease_id']+'/release',200,
              op(state()['control']['revision'],**fields),writer)
    print('PASS new terminal starts fresh; changed binding invalidates stream and locks output',flush=True)
    if local:
        binding=state()['localization']['binding']
        current=c.request('POST','/control/leases',201,op(state()['control']['revision']),writer)
        fields.update({k:current[k] for k in fields})
        time.sleep(.15)
        accepted=c.request('POST','/tasks',202,ref(1,revision=current['control_revision'],
            type='continuous_follow'),writer)['task']
        path='/tasks/'+accepted['task_id']
        eventually(lambda: task()['status']=='RUNNING')
        count=len(sim.goals)
        stop(gateway[0])
        gateway[0]=gateway[1]()
        wait_https(c)
        eventually(lambda: state()['capabilities']['fleet_continuous_follow'])
        assert state()['control']['holder_terminal_id'] is None
        eventually(lambda: task()['status']=='BLOCKED')
        eventually(sim.locked)
        assert c.request('POST',path+'/reference',409,ref(2),writer)['error']['code']=='LEASE_EXPIRED'
        assert not task()['resume_allowed'] and len(sim.goals)==count
        print('PASS restart/reconnect without lease cannot reanimate follow',flush=True)
