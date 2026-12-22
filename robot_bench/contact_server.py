"""Contact-v2 evaluator with optional real-time RTX streaming on a separate port."""
import argparse
import asyncio
import copy
from collections import deque
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
from pathlib import Path
import secrets
import time

from aiohttp import web

from robot_bench.dual_yam import ROOT
from robot_bench.dual_yam_contact import ContactDualYamTask
from robot_bench.yam_server import Evaluation


class ContactEvaluation(Evaluation):
    def __init__(self,output):
        super().__init__(output)
        self.task=ContactDualYamTask()

    @staticmethod
    def hash_sources():
        sources=Evaluation.hash_sources()
        for name in ('robot_bench/contact_dynamics.py','robot_bench/dual_yam_contact.py',
                     'robot_bench/contact_server.py','robot_bench/contact_renderer.py',
                     'robot_bench/rtx_server.py','robot_bench/rtx_renderer.py','robot_bench/rtx_scene.py',
                     'configs/contact_dynamics_v2.json'):
            sources[name]=hashlib.sha256((ROOT/name).read_bytes()).hexdigest()
        return sources

    def command(self,message):
        info=message.get('command')=='info'
        result=super().command(message)
        if info:
            specifications=copy.deepcopy(self.task.parts)
            mechanisms={
                'roller':'Spring-return button and near-end catch; drive-side socket remains engaged until axial withdrawal',
                'end_cap':'Axial detent and bearing friction; two bearing points oppose off-axis motion; spin is permitted',
                'scraper':'Spring-return tab and long two-point guide; tab must remain pressed until the hook clears',
                'water_tank':'Gravity, loaded mass, native compartment walls and seating friction; no latch',
                'water_tank_lid':'Bistable flap catch and finite seal breakaway; close only when seated and aligned',
            }
            for part,description in mechanisms.items():
                specifications[part]['release_mechanism']=description
            result.update({'dynamics_version':self.task.config['version'],
                           'physical_actions':['move'],
                           'release_latch_api':False,
                           'physics_hz':round(1/self.task.model.opt.timestep),
                           'mechanism_parameters':self.task.config,
                           'part_specifications':specifications,
                           'instructions':'Hold buttons while clearing hooks; oppose axial cap extraction; insert and close catches physically. No release/latch API.',
                           'quality_rules':'Removal must remain controlled; installation must remain seated after releasing the gripper. Drops, tank tilt, sustained penetration and connection overload invalidate success.'})
        return result


def live_class():
    from robot_bench.rtx_server import LiveEvaluation
    from robot_bench.contact_renderer import ContactRTXRenderer

    class LiveContactEvaluation(LiveEvaluation,ContactEvaluation):
        def __init__(self,output,width=1280,height=720,fps=20):
            ContactEvaluation.__init__(self,output)
            self.renderer=ContactRTXRenderer(self.task,self.output/'rtx',width,height)
            self.task.reset_case('roller_remove')
            self.jpeg=b'';self.frame_id=0;self.frame_times=deque(maxlen=180)
            self.last_status={};self.requested_view=self.current_view='overview'
            self.busy=False;self.clock_origin=self.sim_origin=self.next_render_time=0
            self.width,self.height=width,height
            self.target_fps=fps
            self.task.frame_hook=self.on_step
            for _ in range(60):self.publish_frame()

        hash_sources=staticmethod(ContactEvaluation.hash_sources)

        def publish_frame(self):
            super().publish_frame()
            self.last_status.update({'dynamics_version':self.task.config['version'],
                                     'physics_hz':round(1/self.task.model.opt.timestep),
                                     'target_stream_fps':self.target_fps,
                                     'quality_failures':sorted(self.task.quality_failures)})

        def on_step(self):
            if self.task.data.time+1e-9<self.next_render_time:return
            self.publish_frame()
            self.next_render_time+=1/self.target_fps
            deadline=self.clock_origin+self.task.data.time-self.sim_origin
            delay=deadline-time.perf_counter()
            if delay>0:time.sleep(delay)

        def command(self,message):
            info=message.get('command')=='info'
            result=super().command(message)
            if info:result.update({'physics_hz':round(1/self.task.model.opt.timestep),'render_resolution':[self.width,self.height],
                                   'target_stream_fps':self.target_fps})
            return result
    return LiveContactEvaluation


async def serve(args):
    executor=ThreadPoolExecutor(max_workers=1,thread_name_prefix='contact-v2')
    loop=asyncio.get_running_loop()
    factory=live_class() if args.rtx else ContactEvaluation
    extra=(args.width,args.height,args.fps) if args.rtx else ()
    evaluation=await loop.run_in_executor(executor,factory,args.output,*extra)
    lock=asyncio.Lock();api_token=secrets.token_urlsafe(24);view_token=secrets.token_urlsafe(18)
    connection={'url':f'http://127.0.0.1:{args.port}/{api_token}/api','dynamics_version':'contact-v2.0'}
    path=args.output/'connection.json';path.write_text(json.dumps(connection));path.chmod(0o600)
    (args.output/'source_hashes.json').write_text(json.dumps(evaluation.fingerprint,indent=2))
    async def api(request):
        try:
            message=await request.json()
            async with lock:result=await loop.run_in_executor(executor,evaluation.command,message)
            return web.json_response({'ok':True,'result':result})
        except (ValueError,TypeError,KeyError) as exc:
            return web.json_response({'ok':False,'error':str(exc)},status=400)
    app=web.Application(client_max_size=64*1024);app.router.add_post(f'/{api_token}/api',api)
    stream_task=None
    if args.rtx:
        (args.output/'viewer.json').write_text(json.dumps({'url':f'http://127.0.0.1:{args.port}/{view_token}/'}))
        async def index(request):
            page=(ROOT/'robot_bench/rtx_viewer.html').read_text()
            page=page.replace('Dual YAM · Live RTX','Dual YAM · Contact v2 · Live RTX')
            page=page.replace('500 Hz',f'{round(1/evaluation.task.model.opt.timestep)} Hz')
            page=page.replace('MuJoCo 物理模拟 · Omniverse 实时路径追踪','任务专用接触与连接模型 · 参数尚待实物标定 · Omniverse RTX')
            return web.Response(text=page,content_type='text/html')
        async def status(request):return web.json_response(evaluation.last_status)
        async def snapshot(request):return web.Response(body=evaluation.jpeg,content_type='image/jpeg')
        async def websocket(request):
            ws=web.WebSocketResponse(heartbeat=20);await ws.prepare(request)
            async def stream():
                last=-1
                while not ws.closed:
                    if last!=evaluation.frame_id:
                        last=evaluation.frame_id;await ws.send_json(evaluation.last_status);await ws.send_bytes(evaluation.jpeg)
                    await asyncio.sleep(1/30)
            sender=asyncio.create_task(stream())
            try:
                async for msg in ws:
                    if msg.type==web.WSMsgType.TEXT:
                        try:
                            data=json.loads(msg.data)
                            if data.get('view') in ('overview','front','top','roller','tank'):evaluation.requested_view=data['view']
                            if 'ping' in data:await ws.send_json({'pong':data['ping']})
                        except (ValueError,TypeError):pass
            finally:sender.cancel()
            return ws
        app.router.add_get(f'/{view_token}/',index);app.router.add_get(f'/{view_token}/ws',websocket)
        app.router.add_get(f'/{view_token}/status',status);app.router.add_get(f'/{view_token}/snapshot.jpg',snapshot)
        async def idle():
            while True:
                start=time.perf_counter()
                if not lock.locked():
                    async with lock:await loop.run_in_executor(executor,evaluation.publish_frame)
                await asyncio.sleep(max(.001,1/args.fps-(time.perf_counter()-start)))
        stream_task=asyncio.create_task(idle())
    runner=web.AppRunner(app);await runner.setup();await web.TCPSite(runner,'127.0.0.1',args.port).start()
    print(f'Contact v2 ready on localhost:{args.port}; connection files in {args.output}',flush=True)
    try:await asyncio.Future()
    finally:
        if stream_task:stream_task.cancel()
        await runner.cleanup()
        if evaluation.renderer is not None:await loop.run_in_executor(executor,evaluation.renderer.close)
        executor.shutdown()


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output',type=Path,default=ROOT/'.cache/yam-contact-v2')
    p.add_argument('--port',type=int,default=8878)
    p.add_argument('--rtx',action='store_true');p.add_argument('--width',type=int,default=1280);p.add_argument('--height',type=int,default=720)
    p.add_argument('--fps',type=int,default=20,help='Target RTX frame rate, independent of the 1 ms physics step')
    args=p.parse_args()
    if not 1<=args.fps<=60:p.error('--fps must be between 1 and 60')
    args.output.mkdir(parents=True,exist_ok=True);asyncio.run(serve(args))


if __name__=='__main__':main()
