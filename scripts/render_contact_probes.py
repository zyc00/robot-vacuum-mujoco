"""Render declared external-load probes of contact v2, never policy successes.

Uses the same loads as probe_contact_mechanics.py. Only the fixture observation
window is shortened to 20 ms so that an unrestrained cap stays in the shot.
Slow motion changes presentation timing only; physics remains at 1 ms.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import subprocess

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from robot_bench.dual_yam import ROOT
from robot_bench.dual_yam_contact import ContactDualYamTask
from robot_bench.contact_renderer import ContactRTXRenderer
from robot_bench.rtx_scene import camera_matrix


JOBS = [
    dict(id='roller_button', title='滚筒：按钮需要一直按住吗？',
         description='同样施加 8 N 提拉力，对比不按按钮、按后松开和持续按住。',
         eye=[-.88,.40,1.04], target=[-.25,-.12,.47],
         segments=[('unpressed','1 / 3  不按按钮',.045,40),
                   ('press_then_release','2 / 3  按后松开，弹簧已回位',.045,40),
                   ('held','3 / 3  持续按住按钮',.045,40)]),
    dict(id='cap_table_drag', title='端盖：只拖动滚筒，能拔下来吗？',
         description='在桌面上对滚筒施加 5 N 水平拉力，观察端盖是否相对滚筒分离。',
         eye=[-.78,.16,.88], target=[-.14,-.29,.40],
         segments=[('table_drag','水平拖动滚筒 · 桌面自然接触与摩擦',.15,20)]),
    dict(id='cap_pull_direction', title='端盖：沿轴拉，与侧向拉有什么区别？',
         description='隔离夹具测试：固定滚筒、关闭重力，分别侧向施力 8 N 和轴向施力 12 N。',
         eye=[-.72,.08,.83], target=[-.22,-.20,.70],
         segments=[('transverse','1 / 2  侧向拉 8 N · 固定滚筒 / 关闭重力',.02,80),
                   ('axial','2 / 2  轴向拉 12 N · 固定滚筒 / 关闭重力',.02,80)]),
]


def point(task, name, local=(0,0,0)):
    body=task.data.body(name)
    return body.xpos+body.xmat.reshape(3,3)@np.array(local)


def force(task, name, value, local=(0,0,0)):
    body=task.data.body(name); value=np.array(value,dtype=float)
    task.data.xfrc_applied[body.id,:3]+=value
    task.data.xfrc_applied[body.id,3:]+=np.cross(point(task,name,local)-body.xipos,value)


def press(task):
    task.data.qfrc_applied[int(task.model.joint('roller_release_button').dofadr[0])]+=3


def load_for(mode):
    def load(task):
        if mode in ('unpressed','press_then_release','held'):
            if mode=='held':press(task)
            force(task,'roller',[0,0,8],(-.12,0,0))
        elif mode=='table_drag':force(task,'roller',[5,0,0])
        else:force(task,'end_cap',[-12,0,0] if mode=='axial' else [0,8,0])
    return load


def prepare(task, mode, original_eq, gravity):
    task.model.eq_data[:]=original_eq
    task.model.opt.gravity[:]=gravity
    task.reset_case('roller_remove' if mode in ('unpressed','press_then_release','held') else 'end_cap_remove')
    if mode=='press_then_release':
        for _ in range(100):task.physics_step(score=False,external_load=press)
        for _ in range(60):task.physics_step(score=False)
    if mode in ('transverse','axial'):
        # Explicit isolated test fixture, not a policy-accessible attachment.
        task._place('roller',[-.2,-.2,.7,1,0,0,0])
        task.model.equality('mount_roller').data[3:6]=[-.05,.15,-.3]
        task.data.eq_active[task.model.equality('mount_roller').id]=1
        task.model.opt.gravity[:]=0
        mujoco.mj_forward(task.model,task.data)
    task.data.time=0
    # Refresh diagnostics for the reset pose without advancing simulation.
    task.data.xfrc_applied[:]=0
    task.data.qfrc_applied[:]=0
    task.connections.apply()


class Overlay:
    def __init__(self,width,height,camera):
        self.w,self.h=width,height
        self.scale=width/1920
        self.view=np.linalg.inv(camera)
        font='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
        self.fonts={n:ImageFont.truetype(font,round(n*self.scale)) for n in (24,28,30,36,44)}

    def project(self,p):
        c=np.r_[p,1.]@self.view
        focal=self.w*38/36
        return np.array([self.w/2+focal*c[0]/-c[2], self.h/2-focal*c[1]/-c[2]])

    def text(self,draw,xy,text,size=28,fill='#f1f6f3'):
        draw.text(tuple(round(v*self.scale) for v in xy),text,font=self.fonts[size],fill=fill)

    def label(self,draw,xy,text,color):
        x,y=map(float,xy);font=self.fonts[24]
        box=draw.textbbox((0,0),text,font=font)
        w,h=box[2],box[3]-box[1]
        x=max(12*self.scale,min(x,self.w-w-24*self.scale))
        y=max(180*self.scale,min(y,self.h-200*self.scale-h))
        pad=8*self.scale
        draw.rounded_rectangle((x-pad,y-pad,x+w+pad,y+h+pad),radius=6*self.scale,fill='#12211f')
        draw.text((x,y-box[1]),text,font=font,fill=color)

    def arrow(self,draw,p,delta,label):
        start,end=self.project(p),self.project(p+np.array(delta))
        color='#6ee4d4';v=end-start;norm=np.linalg.norm(v)
        if norm<1:return
        v/=norm;n=np.array([-v[1],v[0]])
        draw.line([tuple(start),tuple(end)],fill='#10211f',width=max(3,round(10*self.scale)))
        draw.line([tuple(start),tuple(end)],fill=color,width=max(2,round(5*self.scale)))
        draw.polygon([tuple(end),tuple(end-v*19*self.scale+n*10*self.scale),
                      tuple(end-v*19*self.scale-n*10*self.scale)],fill=color)
        self.label(draw,end+[14*self.scale,-28*self.scale],label,color)

    def draw(self,pixels,task,job,segment,step,start_x,phase):
        mode,title,duration,slow=segment
        img=Image.fromarray(pixels).convert('RGB');d=ImageDraw.Draw(img)
        # Opaque text rails leave the native perspective and aspect unchanged.
        d.rectangle((0,0,self.w,162*self.scale),fill='#111c1b')
        d.rectangle((0,self.h-178*self.scale,self.w,self.h),fill='#111c1b')
        self.text(d,(40,20),job['title'],44)
        self.text(d,(40,91),title,30,fill='#bed2c9')
        self.text(d,(1370,30),f'{slow}× 慢动作 · RTX',28,fill='#7fe5d2')
        self.text(d,(1370,91),f'加载时间 {step:3d} ms / {round(duration*1000)} ms',24)
        roller=task.connections.metrics.get('roller',{})
        cap=task.connections.metrics.get('end_cap',{})
        if mode in ('unpressed','press_then_release','held'):
            lift=roller.get('near_end_lift_m',0)*1000
            held=roller.get('button_held',False)
            status='卡钩已越过；另一端仍需退出轴座' if not roller.get('catch_engaged',True) else '卡钩仍约束滚筒'
            stats=f"近端抬升  {lift:.1f} mm       按钮  {'按住' if held else '未按住'}       卡钩净空  10 mm"
            self.arrow(d,point(task,'roller',(-.12,0,0)),[0,0,.10],'提拉 8 N')
            button=self.project(point(task,'roller_release_button'))
            color='#7fe5d2' if held else '#f3c689'
            radius=12*self.scale
            d.ellipse((button[0]-radius,button[1]-radius,button[0]+radius,button[1]+radius),outline=color,width=max(2,round(3*self.scale)))
            self.label(d,button+[38*self.scale,32*self.scale], '按钮测试力 3 N' if mode=='held' else '按钮已松开' if mode=='press_then_release' else '未按按钮',color)
        elif mode=='table_drag':
            displacement=(float(task.pose('roller')[0])-start_x)*1000
            extraction=cap.get('axial_extraction_m',0)*1000
            stats=f'滚筒平移  {displacement:.1f} mm       端盖相对拔出  {extraction:.1f} mm'
            status='端盖随滚筒移动；桌面摩擦未提供足够的反向支撑'
            self.arrow(d,point(task,'roller'),[.10,0,0],'拖动 5 N')
            self.label(d,self.project(point(task,'end_cap'))+[24*self.scale,40*self.scale],'观察端盖是否跟随','#f3c689')
        else:
            extraction=cap.get('axial_extraction_m',0)*1000
            radial=cap.get('radial_offset_m',0)*1000
            stats=f'轴向拔出  {extraction:.1f} mm       径向偏移  {radial:.1f} mm       初始啮合  18 mm'
            status='轴向拉力克服卡紧与滑动阻力，端盖分离' if not task.connections.engaged['end_cap'] else '端盖仍在轴上；侧向力产生偏斜反力与摩擦' if mode=='transverse' else '正在克服卡紧与滑动阻力'
            self.arrow(d,point(task,'end_cap'),[-.10,0,0] if mode=='axial' else [0,.10,0],'轴向 12 N' if mode=='axial' else '侧向 8 N')
            anchor=self.project(point(task,'roller'))
            self.label(d,anchor+[20*self.scale,-100*self.scale],'固定滚筒 · 数值夹具','#f3c689')
        self.text(d,(40,916),stats,30)
        self.text(d,(40,969),status if phase=='final' else '观察测试载荷下的接触响应；机械臂保持初始姿态',28,fill='#bed2c9')
        self.text(d,(40,1025),'Contact v2 · 外部载荷机制测试，非 agent 操作 · 参数未实物标定',24,fill='#9eafa8')
        self.text(d,(1630,1025),'结果定格' if phase=='final' else '初始定格' if phase=='initial' else '物理步长 1 ms',24,fill='#7fe5d2')
        return img


def render_job(task,renderer,job,args,original_eq,gravity):
    output=args.output_dir/(job['id']+'.mp4')
    partial=output.with_suffix('.partial.mp4')
    renderer.camera=camera_matrix(job['eye'],job['target'])
    overlay=Overlay(args.width,args.height,renderer.camera)
    encoder=subprocess.Popen(['ffmpeg','-v','error','-y','-f','rawvideo','-pixel_format','rgb24',
        '-video_size',f'{args.width}x{args.height}','-framerate',str(args.fps),'-i','-',
        '-an','-c:v','libx264','-preset','fast','-crf','18','-pix_fmt','yuv420p',
        '-movflags','+faststart',str(partial)],stdin=subprocess.PIPE)
    count=0;records=[];samples=[]
    def write(img,n=1):
        nonlocal count
        payload=img.tobytes()
        for _ in range(n):encoder.stdin.write(payload)
        count+=n
    try:
        for segment in job['segments']:
            mode,title,duration,slow=segment
            prepare(task,mode,original_eq,gravity)
            start_x=float(task.pose('roller')[0]);trace=[]
            for _ in range(45):pixels=renderer.render()[...,:3]
            first=overlay.draw(pixels,task,job,segment,0,start_x,'initial')
            start_frame=count;write(first,round(.8*args.fps))
            samples.append(first)
            load=load_for(mode);step=0
            frames=round(duration*slow*args.fps)
            for i in range(1,frames+1):
                desired=round(i/(slow*args.fps)/task.model.opt.timestep)
                while step<desired:
                    task.physics_step(score=False,external_load=load);step+=1
                    trace.append({'time_s':step*float(task.model.opt.timestep),
                        'roller_x_m':float(task.pose('roller')[0]),
                        'roller_lift_m':task.connections.metrics['roller']['near_end_lift_m'],
                        'cap_axial_m':task.connections.metrics['end_cap']['axial_extraction_m'],
                        'cap_radial_m':task.connections.metrics['end_cap']['radial_offset_m']})
                pixels=renderer.render()[...,:3]
                write(overlay.draw(pixels,task,job,segment,step,start_x,'motion'))
            # Converge the renderer without advancing physics before the still.
            for _ in range(12):pixels=renderer.render()[...,:3]
            last=overlay.draw(pixels,task,job,segment,step,start_x,'final')
            write(last,round(1.6*args.fps));samples.append(last)
            if segment==job['segments'][-1]:last.save(output.with_suffix('.webp'),quality=93)
            warnings=sum(w.number for w in task.data.warning)
            if warnings:raise RuntimeError(f'MuJoCo warnings in {mode}: {warnings}')
            records.append({'mode':mode,'title':title,'start_video_s':start_frame/args.fps,
                'end_video_s':count/args.fps,'loading_seconds':duration,'slow_motion_factor':slow,
                'initial_hold_seconds':.8,'final_hold_seconds':1.6,'trace':trace,
                'fixture':mode in ('axial','transverse'),'gravity':task.model.opt.gravity.tolist(),
                'numerical_warnings':warnings})
            print(f'{job["id"]} / {mode}: {step} physical steps, {count} video frames',flush=True)
    finally:
        encoder.stdin.close();status=encoder.wait()
    if status:raise RuntimeError('ffmpeg failed')
    partial.replace(output)
    hashes={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in [
        ROOT/'configs/contact_dynamics_v2.json', ROOT/'robot_bench/contact_dynamics.py',
        ROOT/'robot_bench/dual_yam_contact.py', ROOT/'robot_bench/contact_renderer.py',Path(__file__).resolve()]}
    result={k:v for k,v in job.items() if k!='segments'}
    result.update(kind='external-load mechanism probe; NOT a robot-policy rollout',
        dynamics_version=task.config['version'], calibrated=False, physics_timestep_s=float(task.model.opt.timestep),
        camera_motion='fixed within each clip', resolution=[args.width,args.height],fps=args.fps,
        frames=count,duration_seconds=count/args.fps,video=output.name,poster=output.with_suffix('.webp').name,
        source_hashes=hashes,segments=records)
    output.with_suffix('.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    args.review_dir.mkdir(parents=True,exist_ok=True)
    sheet=Image.new('RGB',(960*2,540*math.ceil(len(samples)/2)))
    for i,sample in enumerate(samples):
        sheet.paste(sample.resize((960,540)),((i%2)*960,(i//2)*540))
    sheet.save(args.review_dir/(job['id']+'.jpg'),quality=93)
    return {k:v for k,v in result.items() if k not in ('source_hashes','segments')}


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir',type=Path,default=ROOT/'docs/contact_v2/videos')
    parser.add_argument('--review-dir',type=Path,default=ROOT/'.cache/contact-video-review')
    parser.add_argument('--width',type=int,default=1920)
    parser.add_argument('--height',type=int,default=1080)
    parser.add_argument('--fps',type=int,default=30)
    parser.add_argument('--only',choices=[j['id'] for j in JOBS])
    args=parser.parse_args()
    if args.width*9!=args.height*16 or args.width%2 or args.height%2 or min(args.width,args.height,args.fps)<=0:
        parser.error('Use positive even 16:9 dimensions and positive FPS')
    args.output_dir.mkdir(parents=True,exist_ok=True)
    task=ContactDualYamTask();original_eq=task.model.eq_data.copy();gravity=task.model.opt.gravity.copy()
    renderer=ContactRTXRenderer(task,ROOT/'.cache/contact-video-runtime',args.width,args.height)
    try:
        results=[render_job(task,renderer,job,args,original_eq,gravity) for job in JOBS if not args.only or job['id']==args.only]
    finally:renderer.close()
    if not args.only:(args.output_dir/'manifest.json').write_text(json.dumps(results,ensure_ascii=False,indent=2)+'\n')


if __name__=='__main__':main()
