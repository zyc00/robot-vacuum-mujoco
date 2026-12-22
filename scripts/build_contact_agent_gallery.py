"""Publish all ten new-agent final trials without hiding failed attempts."""
import argparse
import html
import json
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1]


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run',type=Path,required=True)
    parser.add_argument('--output',type=Path,default=ROOT/'docs/contact_v2/agent')
    args=parser.parse_args();out=args.output
    meta=json.loads((args.run/'metadata.json').read_text())
    development=json.loads((args.run/'development_results.json').read_text())
    clips=json.loads((out/'videos/manifest.json').read_text())
    if len(clips)!=10 or len({c['case'] for c in clips})!=10:raise ValueError('Publish the complete final sweep')
    final={r['case']:r for r in json.loads((args.run/'final_results.json').read_text())}
    if any(c['case'] not in final or c['recorded_success']!=final[c['case']]['success'] or
           c['source_episode']!=final[c['case']]['episode'] for c in clips):
        raise ValueError('Videos must match the frozen final evaluation')
    archive='https://github.com/zyc00/robot-vacuum-mujoco/tree/main/'+str(args.run.resolve().relative_to(ROOT))
    cards=[]
    history=[]
    review_path=out/'review_notes.json'
    reviews=json.loads(review_path.read_text()) if review_path.exists() else {}
    for c in clips:
        passed=c['recorded_success'];status='通过' if passed else '未通过'
        failures=[e for e in c['events'] if e['kind']=='quality_failure']
        moments=''.join(f'<button type="button" data-seek="{e["time_s"]+c["initial_hold_seconds"]:.3f}">{e["time_s"]:.2f} s · {html.escape("掉落／失控标记" if e["value"]=="dropped_target" else e["value"])}</button>' for e in failures)
        review=''
        if c['case'] in reviews:
            evidence=json.loads((out/'videos'/(c['case']+'.json')).read_text())
            note=reviews[c['case']]
            if note['actions_sha256']!=evidence['verification']['actions_sha256']:raise ValueError('Review refers to different actions')
            review='<p>'+html.escape(note['observed'])+'</p>'
        attempts=[r for r in development if r['case']==c['case']]
        marks=' '.join(f'<span class="attempt {"pass" if r["success"] else "fail"}" title="开发 episode {r["episode"]} · {r["simulation_seconds"]:.2f} 仿真秒">{r["episode"]}{"✓" if r["success"] else "×"}</span>' for r in attempts)
        history.append(f'<tr><td>{html.escape(c["title"])}</td><td>{len(attempts)}</td><td>{marks}</td><td>{status}</td></tr>')
        cards.append(f'''<article class="clip" id="{c['case']}" data-case="{c['case']}"><div class="clip-heading"><h2>{html.escape(c['title'])}</h2><span class="badge {'pass' if passed else 'fail'}">{status}</span></div><video controls playsinline preload="none" poster="videos/{c['poster']}" aria-label="{html.escape(c['title'])}"><source src="videos/{c['video']}" type="video/mp4"></video><div class="details">{review}<p>{html.escape(c['diagnosis']['summary_cn'])}</p><div class="moments">{moments}</div><p class="links"><span>仿真 {c['simulation_seconds']:.2f} s · 1080p / 30 fps</span><a href="videos/{c['video']}">单独打开 ↗</a><a href="videos/{c['case']}.json">轨迹诊断</a></p></div></article>''')
    page='''<!doctype html><html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>新 Agent · Contact v2 双臂拆装测试</title><style>
*{box-sizing:border-box}body{margin:0;background:#111717;color:#eaf1eb;font:16px/1.75 system-ui,sans-serif}main{max-width:1480px;margin:auto;padding:28px}a{color:#a9d7c1;text-underline-offset:4px}nav{display:flex;justify-content:space-between;gap:16px;flex-wrap:wrap}h1{font-size:clamp(28px,4vw,44px);line-height:1.3;margin:38px 0 12px}p{color:#bdcac2}.notice{padding:18px 22px;border-left:3px solid #e2bc83;background:#2b2920;color:#e0d7c4}.metrics{display:flex;gap:36px;flex-wrap:wrap;margin:24px 0}.metrics strong{display:block;font-size:34px}.metrics span{font-size:13px;color:#aabbaf}.grid{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:24px}.clip{border:1px solid #3b4c42;border-radius:10px;overflow:hidden;background:#1c2722;min-width:0;scroll-margin-top:20px}.clip-heading{padding:14px 20px;display:flex;align-items:center;justify-content:space-between;gap:16px}.clip h2{font-size:22px;margin:0}.badge{font-size:14px;border-radius:4px;padding:1px 10px;white-space:nowrap}.pass{color:#a7e5c3;background:#244e37}.fail{color:#efbc90;background:#583a28}video{display:block;width:100%;height:auto;aspect-ratio:16/9;object-fit:contain;background:#080e0c}.details{padding:12px 20px}.details p{font-size:14px;margin:6px 0 12px}.links{display:flex;gap:8px 16px;flex-wrap:wrap}.links span{color:#9eafa5}.moments{display:flex;gap:8px;flex-wrap:wrap}.moments button{font:13px system-ui;color:#efbc90;background:#392b20;border:1px solid #765336;border-radius:5px;padding:6px 10px;cursor:pointer}.index{display:flex;gap:10px 18px;flex-wrap:wrap;margin:24px 0}.index a{font-size:14px}footer{border-top:1px solid #3b4c42;margin-top:36px;padding:24px 0;font-size:14px}@media(max-width:850px){.grid{grid-template-columns:1fr}main{padding:18px 14px}.metrics{gap:22px}.clip-heading,.details{padding-left:15px;padding-right:15px}}
</style></head><body><main><nav><a href="../index.html">← Contact v2 机制说明</a><a href="ARCHIVE">控制器、完整动作和评测记录 ↗</a></nav><h1>新 Agent · 双臂 YAM 拆装测试</h1>
<p>独立的新会话根据新版观测从头编写控制器。开发后冻结代码，由外部评测器对十项任务各运行一次；下方展示完整最终测试，包含全部失败。控制器发送电机目标，动作由 MuJoCo 接触与动力学执行。</p>
<div class="metrics"><div><strong id="score">SCORE / 10</strong><span>固定初始状态 · 最终通过</span></div><div><strong>DEV</strong><span>开发尝试次数 · 与最终成绩分开</span></div><div><strong>MIN 分钟</strong><span>独立 coding agent 会话耗时</span></div><div><strong>1 ms</strong><span>Contact v2 物理步长</span></div></div>
<p class="notice">本次提供位姿、接触、连接状态、IK 和 RTX 图像，属于<strong>状态辅助的 coding-agent 测试</strong>。参数尚未实物标定；每项一次、固定初始状态，不代表随机场景泛化成功率。CLI 使用默认模型，版本与旧实验不同，不能把分数差异只归因于动力学。</p>
<p>视频按仿真时钟原速 1× 播放，不含编写代码和等待模型的时间；开始定格 0.6 秒、结束定格 2 秒。橙色提示来自评测器的质量失败记录，点时间按钮可跳到发生时刻。安装任务必须松开夹爪并稳定保持，拆卸任务需要完整净空和受控支撑。</p>
<div class="index">INDEX</div><div class="grid">CARDS</div>
<h2>开发尝试与最终测试分开统计</h2><p>下表按实际 episode 顺序保留成功和失败；编号是开发记录编号。探索时第 15–16 次出现脚本重叠，记录保留但不纳入 agent 自述的开发复测成绩。最终测试逐项串行运行。开发中的通过不保证冻结控制器后的最终测试通过。</p><div style="overflow-x:auto"><table style="width:100%;border-collapse:collapse"><thead><tr><th>任务</th><th>尝试次数</th><th>开发记录（✓ 通过 / × 未通过）</th><th>最终一次</th></tr></thead><tbody>HISTORY</tbody></table></div>
<footer><p>评测源码、旧策略与历史记录对新会话不可见。正式测试禁止重试，控制器文件只读。所有最终动作已独立回放核验：成功标志、质量失败、最终位姿、关节状态与控制目标一致。模型配置在开发和最终测试之间没有变化。</p><p>网络仍共享，用于模型服务与本地评测 API；这不是完整网络隔离。旧控制器兼容性审计、外部载荷机制测试和本次新 agent 成绩分别保留。<a href="ARCHIVE/README.md">实验报告与限制</a></p></footer>
</main><script>document.querySelectorAll('video').forEach(video=>video.addEventListener('play',()=>document.querySelectorAll('video').forEach(other=>{if(other!==video)other.pause()})));document.querySelectorAll('[data-seek]').forEach(button=>button.addEventListener('click',()=>{const video=button.closest('.clip').querySelector('video');const seek=()=>{video.pause();const target=Math.min(Number(button.dataset.seek),Math.max(0,video.duration-.05));const start=()=>video.play().catch(()=>{});if(Math.abs(video.currentTime-target)<.02){start();return}video.addEventListener('seeked',start,{once:true});video.currentTime=target};if(video.readyState>=1)seek();else{video.addEventListener('loadedmetadata',seek,{once:true});video.load()}}));</script></body></html>'''
    index=''.join(f'<a href="#{c["case"]}">{html.escape(c["title"])} · {"通过" if c["recorded_success"] else "未通过"}</a>' for c in clips)
    for key,value in {'ARCHIVE':archive,'SCORE':str(meta['final_successes']),'DEV':str(meta['development_episodes']),
                      'MIN':f'{meta["wall_seconds"]/60:.1f}','INDEX':index,'CARDS':''.join(cards),'HISTORY':''.join(history)}.items():page=page.replace(key,value)
    page=page.replace('</style>','th,td{text-align:left;padding:10px 12px;border-bottom:1px solid #3b4c42}td:first-child,td:last-child{white-space:nowrap}.attempt{display:inline-block;font-size:12px;padding:0 6px;border-radius:3px;margin:2px}</style>')
    out.mkdir(parents=True,exist_ok=True);(out/'index.html').write_text(page)
    print(json.dumps({'clips':len(clips),'successes':meta['final_successes'],'page':str(out/'index.html')}))


if __name__=='__main__':main()
