"""Hand three short-lived integration tickets to the current Windows test user."""
import argparse
import ipaddress
import json
import os
from pathlib import Path
import re
import shlex
import subprocess
import tempfile


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host',required=True)
    parser.add_argument('--user',default='nvidia')
    parser.add_argument('--container',default='aether-dev-robot_core-1')
    parser.add_argument('--run-root',required=True)
    parser.add_argument('--publisher',required=True)
    parser.add_argument('--reader',required=True)
    args=parser.parse_args()
    ip=str(ipaddress.IPv4Address(args.host))
    if os.name!='nt' or not all(re.fullmatch(r'windows-[a-z0-9-]{8,56}',t) for t in (args.publisher,args.reader)):
        parser.error('Provide distinct integration Windows terminal IDs on the test workstation')
    if args.publisher==args.reader or not re.fullmatch(r'/tmp/aether-fleet-[a-z0-9-]+',args.run_root):
        parser.error('Unexpected integration root or repeated terminal identity')
    directory=Path(os.environ['LOCALAPPDATA'])/'aether-p0-integration'
    directory.mkdir(exist_ok=True)
    sid=subprocess.check_output(['whoami','/user','/fo','csv','/nh'],text=True).strip().split(',')[-1].strip('"')
    if not re.fullmatch(r'S-[0-9-]+',sid):
        raise RuntimeError('Cannot determine current user SID')
    subprocess.run(['icacls',str(directory),'/inheritance:r','/grant:r','*'+sid+':(OI)(CI)F'],
                   check=True,stdout=subprocess.DEVNULL)
    context=['source /opt/ros/jazzy/setup.bash', 'source /workspace/aether/install/robot_core/setup.bash',
             'source '+shlex.quote(args.run_root+'/install/local_setup.bash')]
    expected=[]
    for slot,port,role,term in [('a',18521,'operator',args.publisher),('b',18522,'operator',args.publisher),
                                 ('b',18522,'observer',args.reader)]:
        vehicle='p0-fleet-'+slot
        expected.append((vehicle,term))
        context.append(shlex.join(['ros2','run','aether_vehicle_gateway','gateway_identity.py',
            '--directory',args.run_root+'/'+vehicle+'/identity','pair','--terminal',term,
            '--role',role,'--address',f'https://{ip}:{port}']))
    remote=shlex.join(['docker','exec','-t',args.container,'bash','-c',' && '.join(context)])
    content=subprocess.check_output(['ssh','-o','StrictHostKeyChecking=yes',args.user+'@'+ip,remote],text=True)
    tickets=[json.loads(line) for line in content.splitlines() if line.startswith('{')]
    if [(i.get('vehicle_id'),i.get('terminal_id')) for i in tickets]!=expected:
        raise RuntimeError('Wrong number or scope of integration tickets')
    fd,tmp=tempfile.mkstemp(dir=directory)
    with os.fdopen(fd,'w',encoding='utf-8') as file:
        json.dump({'fleet_session_id':'p0-fleet-integration','tickets':tickets},file)
    target=directory/'tickets.json'
    os.replace(tmp,target)
    print(f'Issued 3 integration tickets for 120 seconds at {target}')


if __name__=='__main__':
    main()
