"""Freeze a submitted controller and allow one reset per final evaluation case.

The gateway restricts episode retries, not physics. The unchanged external
contact-v2 evaluator owns contacts, motor dynamics, trajectories and scoring.
"""
import argparse
import asyncio
import hashlib
import json
import os
from pathlib import Path
import secrets
import shutil
import subprocess
import time

import aiohttp
from aiohttp import web

ROOT=Path(__file__).resolve().parents[1]


async def main(args):
    run=args.agent_run.resolve();out=args.output.resolve();solver=out/'solver'
    if not (run/'exit.json').exists():raise RuntimeError('Wait until the agent session exits before freezing it')
    solver.mkdir(parents=True,exist_ok=False)
    for name in ('controller.py','yam_client.py','TASK.md'):
        shutil.copy2(run/'solver'/name,solver/name)
    hashes={name:hashlib.sha256((solver/name).read_bytes()).hexdigest() for name in ('controller.py','yam_client.py','TASK.md')}
    (out/'frozen_policy.json').write_text(json.dumps({'frozen_at':time.time(),'files':hashes},indent=2)+'\n')
    backend=json.loads((args.evaluation/'connection.json').read_text())['url']
    token=secrets.token_urlsafe(24)
    (solver/'connection.json').write_text(json.dumps({'url':f'http://127.0.0.1:{args.port}/{token}/api'}))
    (solver/'connection.json').chmod(0o600)
    state={'case':None,'reset_used':False,'rejected':[]}
    async with aiohttp.ClientSession(timeout=aiohttp.ClientTimeout(total=300)) as session:
        async def call(message):
            async with session.post(backend,json=message) as response:return await response.json()
        info=(await call({'command':'info'}))['result']
        if info.get('dynamics_version')!='contact-v2.0':raise RuntimeError('Wrong evaluator version')
        async def proxy(request):
            message=await request.json();command=message.get('command')
            error=None
            if command not in ('info','reset','observe','ik','move','render','finish'):error='Only contact-v2 API commands are allowed'
            if command=='reset':
                if state['reset_used']:error='One reset per final case: retries are disabled'
                elif message.get('case')!=state['case']:error='Reset must match the assigned final case'
                else:state['reset_used']=True
            if error:
                state['rejected'].append({'command':command,'error':error})
                return web.json_response({'ok':False,'error':error},status=400)
            result=await call(message)
            return web.json_response(result,status=200 if result['ok'] else 400)
        app=web.Application();app.router.add_post(f'/{token}/api',proxy)
        runner=web.AppRunner(app);await runner.setup();await web.TCPSite(runner,'127.0.0.1',args.port).start()
        boundary=['bwrap','--ro-bind','/','/','--tmpfs',str(ROOT),
            '--ro-bind',str(ROOT/'.venv'),str(ROOT/'.venv'),'--bind',str(solver),str(solver),
            '--remount-ro',str(ROOT),'--tmpfs','/tmp','--proc','/proc','--dev','/dev',
            '--unshare-pid','--die-with-parent','--chdir',str(solver)]
        for name in hashes:boundary+=['--ro-bind',str(solver/name),str(solver/name)]
        for path in (Path.home()/'.codex',Path.home()/'.ssh'):
            if path.is_dir():boundary+=['--tmpfs',str(path)]
        env={k:v for k,v in os.environ.items() if k in ('HOME','PATH','LANG','LC_ALL','TZ','SSL_CERT_FILE','SSL_CERT_DIR')}
        # Match the submitted `python3 controller.py` entry point. The simulator
        # virtualenv need not contain the solver's numerical dependencies.
        python=shutil.which('python3',path=env.get('PATH'))
        if python is None:raise RuntimeError('python3 is unavailable')
        preflight=subprocess.run(boundary+[python,'-c',
            'import json,sys,numpy,scipy; from yam_client import Client; print(json.dumps(dict(python=sys.executable,numpy=numpy.__version__,scipy=scipy.__version__)))'],
            env=env,capture_output=True,text=True,check=True)
        (out/'environment.json').write_text(preflight.stdout)
        results=[]
        try:
            for case in info['cases']:
                state.update(case=case,reset_used=False,rejected=[])
                baseline=json.loads((args.evaluation/'results.json').read_text()) if (args.evaluation/'results.json').exists() else []
                start=time.time();timed_out=False;host_initialized=False
                with (out/(case+'.private.log')).open('w') as log:
                    os.chmod(log.name,0o600)
                    proc=await asyncio.create_subprocess_exec(*boundary,python,
                        'controller.py','--case',case,stdout=log,stderr=log,env=env)
                    try:await asyncio.wait_for(proc.wait(),timeout=600)
                    except asyncio.TimeoutError:
                        timed_out=True;proc.terminate()
                        try:await asyncio.wait_for(proc.wait(),timeout=5)
                        except asyncio.TimeoutError:proc.kill();await proc.wait()
                if not state['reset_used']:
                    # Preserve a zero-action failed attempt when the program
                    # cannot even start. Do not repair or edit the policy.
                    await call({'command':'reset','case':case});host_initialized=True
                finished=await call({'command':'finish'})
                records=json.loads((args.evaluation/'results.json').read_text())
                fresh=records[len(baseline):]
                if len(fresh)!=1 or fresh[0]['case']!=case:raise RuntimeError('Final protocol requires exactly one episode per assigned case')
                if any(hashlib.sha256((solver/f).read_bytes()).hexdigest()!=h for f,h in hashes.items()):raise RuntimeError('Frozen controller changed')
                result=fresh[0]|{'controller_returncode':proc.returncode,'wall_seconds':time.time()-start,
                    'timed_out':timed_out,'host_initialized_empty_episode':host_initialized,
                    'host_closed_unfinished_episode':bool(finished.get('result',{}).get('episode')),
                    'gateway_rejections':list(state['rejected'])}
                results.append(result)
                (out/'final_results.json').write_text(json.dumps(results,indent=2)+'\n')
                print(json.dumps(result),flush=True)
        finally:await runner.cleanup()
    (out/'complete.json').write_text(json.dumps({'cases':len(results),'successes':sum(r['success'] for r in results),
        'policy_unchanged':True,'protocol':'one fixed reset per case; no retries; no host controller edits'},indent=2)+'\n')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--agent-run',type=Path,required=True)
    parser.add_argument('--evaluation',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--port',type=int,default=8880)
    asyncio.run(main(parser.parse_args()))
