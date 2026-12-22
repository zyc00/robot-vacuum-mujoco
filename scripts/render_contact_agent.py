"""RTX videos of new contact-v2 agent actions, with independent replay checks."""
import argparse
import json
from pathlib import Path
import subprocess
import textwrap

from PIL import Image,ImageDraw,ImageFont

from robot_bench.contact_replay import replay_episode,verify_sources
from robot_bench.contact_renderer import ContactRTXRenderer
from robot_bench.dual_yam import ROOT
from robot_bench.dual_yam_contact import ContactDualYamTask
from robot_bench.rtx_scene import camera_matrix

NAMES={'roller':'滚筒','end_cap':'端盖','scraper':'刮条','water_tank_lid':'水箱盖','water_tank':'水箱'}
FLAGS={'dropped_target':'目标掉落','tank_tilt':'水箱过度倾斜','connection_overload':'连接过载','excessive_penetration':'持续过度穿透'}


def render_episode(task,renderer,folder,cameras,args):
    expected=json.loads((folder/'result.json').read_text())
    case=expected['case'];part,operation=case.rsplit('_',1)
    title=NAMES[part]+('拆卸' if operation=='remove' else '安装')
    camera=cameras['cases'][case];renderer.camera=camera_matrix(camera['eye'],camera['target'])
    output=args.output_dir/(case+'.mp4');partial=output.with_suffix('.partial.mp4')
    scale=args.width/1920
    fonts={size:ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',round(size*scale)) for size in (24,28,32,42)}
    encoder=subprocess.Popen(['ffmpeg','-v','error','-y','-f','rawvideo','-pixel_format','rgb24',
        '-video_size',f'{args.width}x{args.height}','-framerate',str(args.fps),'-i','-',
        '-an','-c:v','libx264','-preset','fast','-crf','18','-pix_fmt','yuv420p','-movflags','+faststart',str(partial)],stdin=subprocess.PIPE)
    count=0;next_frame=0.;samples=[];poster=None
    review_times=[expected['simulation_seconds']*f for f in (.2,.4,.6,.8)]
    def compose(pixels,phase,action_index=-1,summary=None):
        picture=Image.fromarray(pixels).convert('RGB');d=ImageDraw.Draw(picture)
        d.rectangle((0,0,args.width,134*scale),fill='#111c1b')
        d.rectangle((0,args.height-158*scale,args.width,args.height),fill='#111c1b')
        def text(x,y,value,size=28,color='#e9f1ec'):
            d.text((round(x*scale),round(y*scale)),value,font=fonts[size],fill=color)
        text(36,17,f'新 agent 策略 · {title}',42)
        text(36,81,f'Contact v2.0  |  最终测试 #{expected["episode"]}  |  动作 {max(0,action_index+1)} / {expected["actions"]}',24,'#a9c0b4')
        text(1480,25,'RTX · 原速 1×',28,'#7fdfcc')
        text(1480,79,f'仿真 {task.data.time:.2f} / {expected["simulation_seconds"]:.2f} s',24)
        contacts=task.contact_state.get(part,{})
        m=task.connections.metrics.get(part,{})
        grasp='已建立' if contacts.get('grasped') else '未建立'
        if part=='roller':metric=f"按钮 {'按住' if m.get('button_held') else '松开'} · 卡钩 {'约束中' if m.get('catch_engaged') else '已越过'} · 轴座 {'啮合' if m.get('socket_engaged') else '已脱离'}"
        elif part=='end_cap':metric=f"轴向拔出 {m.get('axial_extraction_m',0)*1000:.1f} mm · 轴孔 {'啮合' if m.get('engaged') else '已脱离'}"
        elif part=='scraper':metric=f"按扣 {'按住' if m.get('button_held') else '松开'} · 导向 {'啮合' if m.get('guide_engaged') else '已脱离'}"
        elif part=='water_tank_lid':metric=f"翻扣角度 {m.get('latch_angle_rad',0)*57.2958:.1f}° · 盖体间隙 {m.get('seal_gap_m',0)*1000:.1f} mm"
        else:metric=f"箱体高度 {task.pose(part)[2]:.3f} m · 最大倾斜 {task.maximum_tank_tilt:.1f}°"
        text(36,936,f'目标夹持接触：{grasp}   |   {metric}',28)
        if summary:
            lines=textwrap.wrap(summary,62)[:2]
            for i,line in enumerate(lines):text(36,981+i*37,line,24,'#7fdfcc' if task.success else '#f4be8c')
        else:
            flags='、'.join(FLAGS.get(f,f) for f in sorted(task.quality_failures))
            text(36,986,'质量失败：'+flags if flags else '执行 agent 提交的电机指令；抓取与装配依靠 MuJoCo 接触',28,'#f4be8c' if flags else '#a9c0b4')
            text(36,1032,'独立新会话编写的控制器 · 固定初始条件 · 参数尚未实物标定',24,'#91a79b')
        return picture
    def write(picture,n=1):
        nonlocal count
        payload=picture.tobytes()
        for _ in range(n):encoder.stdin.write(payload)
        count+=n
    def initial(s):
        for _ in range(45):pixels=renderer.render()[...,:3]
        picture=compose(pixels,'initial');write(picture,round(.6*args.fps));samples.append(picture)
    def frame(s,index,events):
        nonlocal next_frame,poster
        if s.data.time+1e-9<next_frame:return
        pixels=renderer.render()[...,:3];picture=compose(pixels,'motion',index)
        write(picture);next_frame+=1/args.fps
        if review_times and s.data.time+1e-9>=review_times[0]:samples.append(picture);review_times.pop(0)
        if poster is None and s.data.time>=.65*expected['simulation_seconds']:poster=picture
    try:
        verified=replay_episode(folder,task,frame,initial)
        for _ in range(12):pixels=renderer.render()[...,:3]
        summary=('通过：' if task.success else '未通过：')+verified['diagnosis']['summary_cn']
        final=compose(pixels,'final',expected['actions']-1,summary)
        write(final,round(2.*args.fps));samples.append(final)
    finally:
        encoder.stdin.close();status=encoder.wait()
    if status:raise RuntimeError('ffmpeg failed')
    partial.replace(output)
    (poster if poster is not None else final).save(output.with_suffix('.webp'),quality=93)
    result={'case':case,'title':title,'source_episode':expected['episode'],'recorded_success':expected['success'],
        'kind':'new agent controller; independent motor-action replay on contact-v2.0',
        'dynamics_version':'contact-v2.0','video':output.name,'poster':output.with_suffix('.webp').name,
        'resolution':[args.width,args.height],'fps':args.fps,'frames':count,'duration_seconds':count/args.fps,
        'simulation_seconds':expected['simulation_seconds'],'playback_speed':1.,'initial_hold_seconds':.6,
        'final_hold_seconds':2.,'camera':camera,'camera_motion':'fixed','verification':verified}
    output.with_suffix('.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    args.review_dir.mkdir(parents=True,exist_ok=True)
    sheet=Image.new('RGB',(1920,1080))
    for i,picture in enumerate(samples[:6]):sheet.paste(picture.resize((640,360)),((i%3)*640,(i//3)*360))
    # Keep native aspect ratio; two rows leave a spare caption-free third row.
    sheet.crop((0,0,1920,720)).save(args.review_dir/(case+'.jpg'),quality=92)
    print(json.dumps({'case':case,'success':bool(task.success),'duration':count/args.fps,'verified':verified['verified']}),flush=True)
    return {k:v for k,v in result.items() if k!='verification'}|{'diagnosis':verified['diagnosis'],'events':verified['events']}


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--run',type=Path,required=True)
    p.add_argument('--output-dir',type=Path,default=ROOT/'docs/contact_v2/agent/videos')
    p.add_argument('--review-dir',type=Path,default=ROOT/'.cache/contact-agent-review')
    p.add_argument('--width',type=int,default=1920);p.add_argument('--height',type=int,default=1080)
    p.add_argument('--fps',type=int,default=30);p.add_argument('--case')
    p.add_argument('--cameras',type=Path,default=ROOT/'configs/contact_agent_cameras.json')
    args=p.parse_args()
    if min(args.width,args.height,args.fps)<=0 or args.width%2 or args.height%2 or args.width*9!=args.height*16:p.error('Use positive even 16:9 dimensions')
    verify_sources(args.run);base=args.run/'episodes' if (args.run/'episodes').is_dir() else args.run
    paths=sorted(base.glob('*/result.json'))
    if args.case:paths=[p for p in paths if json.loads(p.read_text())['case']==args.case]
    if not paths:p.error('No episodes selected')
    cases=[json.loads(p.read_text())['case'] for p in paths]
    if len(cases)!=len(set(cases)):p.error('Input must have one final episode per case')
    args.output_dir.mkdir(parents=True,exist_ok=True)
    cameras=json.loads(args.cameras.read_text())
    task=ContactDualYamTask();renderer=ContactRTXRenderer(task,ROOT/'.cache/contact-agent-video-runtime',args.width,args.height)
    try:results=[render_episode(task,renderer,p.parent,cameras,args) for p in paths]
    finally:renderer.close()
    manifest=args.output_dir/'manifest.json'
    if args.case and manifest.exists():
        previous={r['case']:r for r in json.loads(manifest.read_text())}
        previous.update({r['case']:r for r in results})
        results=sorted(previous.values(),key=lambda r:r['source_episode'])
    manifest.write_text(json.dumps(results,ensure_ascii=False,indent=2)+'\n')


if __name__=='__main__':main()
