"""Build the v2 mechanics report without relabeling archived v1 outcomes."""
import html
import json
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'docs/contact_v2'


def main():
    audit=json.loads((OUT/'legacy_action_audit.json').read_text())
    live=json.loads((OUT/'live_smoke.json').read_text())
    clips=json.loads((OUT/'videos/manifest.json').read_text())
    agent=json.loads((ROOT/'experiments/contact_v2_20261222_01/metadata.json').read_text())
    videos=''.join(f'''<section class="clip"><video controls playsinline preload="none" poster="videos/{html.escape(c['poster'])}" aria-label="{html.escape(c['title'])}"><source src="videos/{html.escape(c['video'])}" type="video/mp4"></video><div class="clip-body"><h3>{html.escape(c['title'])}</h3><p>{html.escape(c['description'])}</p><p class="clip-links"><span>{c['duration_seconds']:.1f} 秒 · 1080p / 30 fps</span><a href="videos/{html.escape(c['video'])}">单独打开视频 ↗</a><a href="videos/{html.escape(c['id'])}.json">载荷与轨迹数据</a></p></div></section>''' for c in clips)
    names={'roller':'滚筒','end_cap':'端盖','scraper':'刮条','water_tank_lid':'水箱盖','water_tank':'水箱'}
    specs=[
        ('滚筒','持续按压 + 两端支撑','按钮松开、弹簧回位后，卡钩重新阻止取出。先让近端越过卡钩，再退出另一端轴座；夹爪靠实际接触和摩擦承载。'),
        ('端盖','轴向拔出 + 反向支撑','加入卡紧峰值、滑动阻力和轴孔偏斜反力；偏载越大，轴向摩擦也越大。桌面拖动滚筒时，端盖通常随它一起运动；有足够反向支撑才可拔出。未添加视频没有证据支持的强制旋拧。'),
        ('刮条','弹性按扣 + 长导向槽','按扣具有独立弹簧行程。两处分离的导向接触保留长件偏斜、阻碍和摩擦；抬起一端不等于整条脱离。'),
        ('水箱盖','翻扣 + 密封阻力','翻扣有闭合和打开两个稳定位置。开扣后仍需克服密封阻力，并稳定箱体；盖合对齐后才能重新扣住。'),
        ('整只水箱','重量 + 槽壁 + 抓取摩擦','移除箱体与基站的软件固定。加入估计水载荷及其重心、惯量；槽壁接触和座部阻力保留提取、歪斜与装回困难。')]
    cards=''.join(f'<article><h3>{a}</h3><h4>{b}</h4><p>{c}</p></article>' for a,b,c in specs)
    rows=[]
    for entry in audit['episodes']:
        part,op=entry['case'].rsplit('_',1)
        name=names[part]+('拆下' if op=='remove' else '装回')
        quality='、'.join(entry['quality_failures']) or '—'
        rows.append(f'<tr><td>{name}</td><td>{"通过" if entry["v1_success"] else "未通过"}</td><td>{"通过" if entry["v2_success"] else "未通过"}</td><td>{html.escape(quality)}</td></tr>')
    page='''<!doctype html><html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>Contact v2 · 任务专用动力学</title><style>
*{box-sizing:border-box}body{margin:0;background:#111717;color:#eaf1eb;font:16px/1.75 system-ui,sans-serif}main{max-width:1200px;margin:auto;padding:28px}a{color:#a9d7c1;text-underline-offset:4px}nav{display:flex;justify-content:space-between;gap:20px;flex-wrap:wrap}h1{font-size:clamp(29px,4vw,44px);line-height:1.3;margin:40px 0 12px}h2{font-size:25px;margin:40px 0 14px}h3{font-size:21px;margin:0}h4{font-size:15px;color:#a9d7c1;margin:6px 0 12px}p{color:#bdcac2}.notice{padding:18px 22px;border-left:3px solid #e2bc83;background:#2b2920;color:#e0d7c4}.grid{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:16px}article{padding:22px;background:#1c2722;border:1px solid #3b4c42;border-radius:10px}article p{font-size:14px;margin-bottom:0}.figure{background:white;border-radius:10px;padding:10px}img{display:block;width:100%;height:auto}.caption{font-size:13px}.table{overflow-x:auto}table{width:100%;border-collapse:collapse;white-space:nowrap}th,td{text-align:left;padding:10px 14px;border-bottom:1px solid #3a4b41}th{color:#a9d7c1}.metrics{display:flex;gap:36px;flex-wrap:wrap;margin:26px 0}.metrics strong{display:block;font-size:30px}.metrics span{font-size:13px;color:#aabbaf}footer{border-top:1px solid #3b4c42;margin-top:36px;padding:24px 0;font-size:14px}@media(max-width:850px){.grid{grid-template-columns:repeat(2,minmax(0,1fr))}}@media(max-width:560px){main{padding:18px 14px}.grid{grid-template-columns:1fr}.metrics{gap:22px}}
.videos{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:22px}.clip{background:#1c2722;border:1px solid #3b4c42;border-radius:10px;overflow:hidden;min-width:0}.clip:first-child{grid-column:1/-1}.clip video{display:block;width:100%;height:auto;aspect-ratio:16/9;object-fit:contain;background:#080e0c}.clip-body{padding:18px 22px}.clip h3{font-size:20px}.clip p{font-size:14px;margin:9px 0}.clip-links{display:flex;gap:10px 20px;flex-wrap:wrap}.clip-links span{color:#aabbaf}#videos{scroll-margin-top:24px}@media(max-width:850px){.videos{grid-template-columns:1fr}.clip-body{padding:14px 16px}}
</style></head><body><main><nav><a href="../dual_yam/">← v1 任务视频归档</a><a href="https://github.com/zyc00/robot-vacuum-mujoco/blob/main/docs/contact_dynamics_v2.md">完整模型与复现说明 ↗</a></nav>
<h1>Contact v2 · 任务专用接触与动力学</h1>
<p>把按钮、卡钩、轴孔、长导向、密封件和水载荷分别建模。抓取继续依靠 MuJoCo 接触与摩擦；策略只发送电机目标，不再调用软件释放或锁定。</p>
<p class="notice"><strong>基于机制假设的降阶原型，尚未实物标定。</strong>视频能帮助判断操作方向和先后关系，无法给出摩擦、卡紧力和间隙。参数均可配置；下面的力学测试验证模型行为，不证明它已经等同于真实机器。</p>
<h2>新 agent 独立评测：AGENT_SCORE / 10 通过</h2>
<p>新会话从头编写控制器，完成 AGENT_DEV 次开发尝试；随后冻结代码，对十项任务各复测一次。全部动作已独立回放核验。端盖安装、水箱拆卸、水箱安装和箱盖安装未通过，视频保留完整失败过程。</p>
<p><a href="agent/index.html"><strong>观看新版 agent 的十条 RTX 操作视频，包括四条失败 ↗</strong></a> · <a href="https://github.com/zyc00/robot-vacuum-mujoco/tree/main/experiments/contact_v2_20261222_01">控制器与评测记录</a></p>
<h2 id="videos">新版动力学 · 三段对照视频</h2>
<p>Omniverse RTX 渲染实际 MuJoCo 状态。视频是<strong>外部施力的机制测试</strong>，机械臂保持初始姿态；不是新版 agent 完成任务的演示。20× / 40× / 80× 慢动作已在画面中标明，物理步长保持 1 ms。每组测试前后有定格，切换条件时重置场景。</p>
<div class="videos">VIDEOS</div>
<p class="caption">端盖方向测试使用明确声明的数值夹具固定滚筒，并关闭重力以隔离连接响应；正式策略不能调用这个夹具。按钮视频只展示近端越过卡钩，仍需继续退出另一端轴座。建议全屏观看；若内嵌播放器加载较慢，可点“单独打开视频”。</p>
<div class="metrics"><div><strong>5 类</strong><span>连接机制 · 10 项拆装任务</span></div><div><strong>35 项</strong><span>15 项新测试 + 20 项原有测试通过</span></div><div><strong>1 ms</strong><span>新版物理步长</span></div></div>
<div class="grid">CARDS</div>
<h2>机制对照测试</h2>
<div class="figure"><a href="mechanism_probes.png"><img src="mechanism_probes.png" alt="滚筒持续按压、端盖桌面拖动和夹具拔出三个力学对照实验"></a></div>
<p class="caption">图中使用明确施加的测试载荷，端盖拔出测试固定滚筒。这些是机制测试，不是机械臂自主操作视频；全部数值为当前参数假设下的仿真结果。<a href="mechanism_probes.json">原始数据</a> · <a href="https://github.com/zyc00/robot-vacuum-mujoco/blob/main/configs/contact_dynamics_v2.json">参数配置</a></p>
<p>成功判据同时检查接触控制、稳定性和处理质量。失手掉落、水箱过度倾斜、持续穿透或连接过载会使任务不通过；安装后必须松开夹爪并保持稳定。</p>
<h2>旧控制器回放审计</h2>
<p>同一组旧指令在 v1 为 8/10，通过新版 API 与机制重放为 V2 / 10。旧指令包含新版拒绝的 release/latch 请求，控制器尚未适配；这不是新版 agent 成绩，也不能单凭分数下降证明真实性提高。十项回放的 MuJoCo 数值警告均为零。</p>
<div class="table"><table><thead><tr><th>任务</th><th>旧版 v1</th><th>新版旧指令回放</th><th>额外质量诊断</th></tr></thead><tbody>ROWS</tbody></table></div>
<p class="caption"><a href="legacy_action_audit.json">完整审计 JSON</a> · 旧版源码、资产与实验记录保留，308 个冻结文件的哈希未改变。</p>
<h2>RTX 兼容性检查</h2>
<p>本地 720p 连续画面与动作接口已打通，测试期间保持 1 ms 物理步长。2 秒仿真实耗 WALL 秒，收到约 FPS 帧/秒，实时比为 RTF。这个测试是静止保持动作，且同机还有旧版 RTX 服务运行；不是复杂接触任务的最坏情况测试。</p>
<p class="caption"><a href="live_smoke.json">性能检查原始记录</a> · 没有把配置的目标帧率当成实测结果。</p>
<footer>新 agent 的独立评测已完成。下一步需要测量按钮力—位移、端盖拔出/插入力、湿滚筒滑移阈值和装配间隙，再做参数随机化与多次评测。水体目前只增加刚体负载与惯量，尚未模拟液面晃动、流动和泄漏。</footer>
</main><script>document.querySelectorAll('video').forEach(video=>video.addEventListener('play',()=>document.querySelectorAll('video').forEach(other=>{if(other!==video)other.pause()})));</script></body></html>'''
    for key,value in {'CARDS':cards,'VIDEOS':videos,'ROWS':''.join(rows),'V2':str(audit['v2_successes']),
                      'AGENT_SCORE':str(agent['final_successes']),'AGENT_DEV':str(agent['development_episodes']),
                      'WALL':f"{live['wall_seconds']:.2f}",'FPS':f"{live['frame_rate_during_action']:.1f}",
                      'RTF':f"{live['real_time_factor']:.2f}×"}.items():page=page.replace(key,value)
    (OUT/'index.html').write_text(page)
    print('Built contact-v2 report')


if __name__=='__main__':main()
