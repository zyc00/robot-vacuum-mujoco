"""Build the public ten-task replay gallery from verified video metadata."""
import html
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
PAGE = ROOT / 'docs/dual_yam/index.html'
PARTS = [('roller', '滚筒'), ('end_cap', '端盖'), ('scraper', '刮条'),
         ('water_tank_lid', '水箱盖'), ('water_tank', '水箱')]
CAPTIONS = {
    'roller_remove': '按下蓝色释放按钮后夹取滚筒；转移中滚筒滑落到桌面，最终离开安装区域。',
    'roller_install': '从桌面夹起滚筒，移到槽口，张开夹爪并等待落稳后锁定。',
    'end_cap_remove': '旧版中移动滚筒即可让端盖留在桌面。缺少真实拔出阻力，此结果不能证明真实端盖拆卸可行。',
    'end_cap_install': '双臂分别对齐端盖和滚筒，经过位置与转角微调后装回。',
    'scraper_remove': '夹住刮条并向上提离卡槽。',
    'scraper_install': '偏移抓取位置以避开机壳，将刮条送回导向槽。',
    'water_tank_lid_remove': '拉开黑色翻扣；箱盖翻落到桌面后被继续推开，水箱保持直立。',
    'water_tank_lid_install': '抓住盖缘，抬高移过箱口，再对齐盖合并通过锁定检查。',
    'water_tank_remove': '夹爪在提起时失去接触，水箱仍留在基站内，任务未完成。',
    'water_tank_install': '抓取只抬起一侧，水箱滑脱并倾倒，未装回基站。',
}


def main():
    records = json.loads((ROOT / 'experiments/dual_yam_20261222/final_results.json').read_text())
    clips = json.loads((PAGE.parent / 'videos/manifest.json').read_text())
    by_case = {c['case']: c for c in clips}
    assert len(clips) == len(by_case) == len(records) == 10
    for row in records:
        clip = by_case[row['case']]
        assert clip['source_episode'] == row['episode']
        assert clip['replay_success'] == row['success'] and clip['max_final_part_pose_error'] <= 1e-6
        assert (PAGE.parent / 'videos' / clip['video']).is_file()
        assert (PAGE.parent / 'videos' / clip['poster']).is_file()
    sections = []
    for part, title in PARTS:
        cards = []
        for action, verb in [('remove', '拆下'), ('install', '装回')]:
            case = part + '_' + action
            clip = by_case[case]
            outcome = 'v1 通过' if clip['recorded_success'] else 'v1 未完成'
            badge = 'pass' if clip['recorded_success'] else 'fail'
            name = verb + title
            source, poster = 'videos/' + clip['video'], 'videos/' + clip['poster']
            cards.append(f'''<article id="{case}" class="clip" data-case="{case}">
<div class="card-title"><h3>{name}</h3><span class="badge {badge}">{outcome}</span></div>
<video controls playsinline preload="none" poster="{poster}" width="1920" height="1080" aria-label="{name}，{outcome}"><source src="{source}" type="video/mp4"></video>
<p class="caption">{html.escape(CAPTIONS[case])}</p>
<div class="clip-meta"><span>{clip['duration_seconds']:.1f} 秒 · 1080p / 30 FPS</span><a href="{source}" download>下载 MP4 ↓</a></div>
</article>''')
        sections.append(f'<section id="{part}"><h2>{title}拆装</h2><div class="grid">'+''.join(cards)+'</div></section>')
    navigation = ''.join(f'<a href="#{key}">{title}</a>' for key, title in PARTS)
    passed = sum(r['success'] for r in records)
    page = '''<!doctype html>
<html lang="zh-CN">
<head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<meta name="description" content="双臂 YAM 的十项扫地机器人维护任务：1080p RTX 连续动作回放、独立核验结果，以及成功与失败过程。">
<title>双臂 YAM · 十项任务视频</title>
<style>
*{box-sizing:border-box}html{scroll-behavior:smooth;scroll-padding-top:24px}body{margin:0;background:#111717;color:#edf0eb;font:16px/1.7 system-ui,sans-serif}main{max-width:1400px;margin:auto;padding:28px}a{color:#acd9c6;text-underline-offset:4px}nav{display:flex;justify-content:space-between;gap:16px;flex-wrap:wrap}h1{font-size:clamp(28px,4vw,42px);line-height:1.3;font-weight:550;letter-spacing:-.025em;margin:38px 0 14px}h2{font-size:24px;font-weight:550;margin:0 0 18px}h3{font-size:18px;font-weight:550;margin:0}.intro{max-width:950px;color:#b5c3bb}.metrics{display:flex;gap:42px;flex-wrap:wrap;margin:26px 0}.metrics strong{display:block;font-size:30px;font-weight:550}.metrics span{color:#9eafa5;font-size:14px}.jump{display:flex;gap:10px;flex-wrap:wrap;margin:28px 0 38px}.jump a{border:1px solid #40534a;border-radius:24px;padding:6px 20px;text-decoration:none}.jump a:hover{background:#253d32}section{margin:0 0 40px;scroll-margin-top:20px}.grid{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:22px}.clip{min-width:0;background:#192220;border:1px solid #34433c;border-radius:12px;overflow:hidden;scroll-margin-top:24px}.card-title{display:flex;align-items:center;justify-content:space-between;gap:12px;padding:15px 18px}.badge{font-size:13px;border-radius:16px;padding:2px 11px;border:1px solid}.pass{color:#add8ba;border-color:#466c53;background:#243b2d}.fail{color:#efc798;border-color:#7c6040;background:#3d3023}video{display:block;width:100%;height:auto;aspect-ratio:16/9;object-fit:contain;background:#29332f}.caption{color:#c1cbc4;padding:0 18px;min-height:3.4em;font-size:14px}.clip-meta{display:flex;justify-content:space-between;gap:10px;flex-wrap:wrap;padding:0 18px 18px;color:#94a69b;font-size:13px}.report{padding:20px 0;border-top:1px solid #35463c}footer{color:#9eafa5;font-size:13px;max-width:1080px;padding-bottom:16px}@media(max-width:760px){main{padding:18px 14px}.grid{grid-template-columns:1fr}.metrics{gap:26px}.metrics strong{font-size:27px}.jump{gap:8px}.jump a{padding:5px 14px}.caption{min-height:0}}@media(prefers-reduced-motion:reduce){html{scroll-behavior:auto}}
</style></head>
<body><main>
<nav><a href="../../">← 模型与材质图库</a><a href="https://github.com/zyc00/robot-vacuum-mujoco">GitHub 项目 ↗</a></nav>
<h1>双臂 YAM · 十项任务视频</h1>
<p class="intro"><strong>旧版简化动力学 v1 回放。</strong>以下 8/10 仅表示旧判据通过。按钮持续按压、轴向拔出阻力和带水载荷等机制已在独立的 <a href="../contact_v2/">Contact v2</a> 中补充；这些视频不代表新版或真实机器的拆装能力。</p>
<p class="intro">每个任务一条完整视频。使用固定的斜侧机位，让夹爪、零件和装配位置保持可见；连续播放全部动作，保留滑落、碰撞和未完成的过程。支持全屏观看或下载。</p>
<div class="metrics"><div><strong>10 段</strong><span>v1 全部最终测试</span></div><div><strong>1080p</strong><span>30 FPS · RTX 路径追踪</span></div><div><strong id="score">SCORE / 10</strong><span>旧版简化判据下通过的任务</span></div></div>
<div class="jump" aria-label="按部件跳转">NAVIGATION</div>
SECTIONS
<p class="report"><a href="https://github.com/zyc00/robot-vacuum-mujoco/blob/main/experiments/dual_yam_20261222/README.md">实验报告、控制器与动作记录 ↗</a> · <a href="https://github.com/zyc00/robot-vacuum-mujoco/blob/main/docs/dual_yam_benchmark.md">实时场景与部署说明 ↗</a></p>
<footer><p>视频由已保存的电机指令重新执行物理模拟后渲染，成功标志与最终零件位姿已独立核验。动作原速播放，开头停留 0.6 秒、结尾停留 1 秒；这是离线导出的 1080p 回放，实时服务此前在 720p 下实测约 29 FPS。</p><p>本次 agent 可读取位姿与接触信息；十项测试使用固定初始状态，部分前置拆卸由重置完成。8/10 不代表随机场景泛化成功率。水箱液面是静态视觉模型，未模拟流动；成功评分也不代表操作没有碰撞或损伤风险。</p></footer>
</main><script>
document.addEventListener('play',event=>{if(event.target instanceof HTMLVideoElement){document.querySelectorAll('video').forEach(video=>{if(video!==event.target)video.pause()})}},true);
</script></body></html>
'''
    page = page.replace('SCORE', str(passed)).replace('NAVIGATION', navigation).replace('SECTIONS', '\n'.join(sections))
    PAGE.write_text(page)
    print(f'Built {len(clips)} video cards; {passed}/10 evaluated successes')


if __name__ == '__main__':
    main()
