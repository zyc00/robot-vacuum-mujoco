"""Independent action-log replay and observable diagnostics for contact-v2 trials."""
import hashlib
import json
from pathlib import Path

import numpy as np

from robot_bench.dual_yam import ROOT
from robot_bench.dual_yam_contact import ContactDualYamTask


def verify_sources(directory):
    hashes=json.loads((Path(directory)/'source_hashes.json').read_text())
    changed=[name for name,digest in hashes.items()
             if hashlib.sha256((ROOT/name).read_bytes()).hexdigest()!=digest]
    if changed:raise RuntimeError(f'Evaluated sources changed: {changed}')
    return len(hashes)


def diagnosis(task):
    part,operation=task.case.rsplit('_',1)
    quality=sorted(task.quality_failures)
    labels={'dropped_target':'评测器检测到目标掉落','tank_tilt':'水箱倾斜超过限值',
            'connection_overload':'连接载荷超过限值','excessive_penetration':'出现持续过度穿透'}
    reasons=[labels.get(q,q) for q in quality]
    contacts=task.contact_state.get(part,{})
    aligned=task.alignment(part)
    evidence=task.max_grasp_duration[part]
    if part=='end_cap':evidence=max(evidence,task.max_grasp_duration['roller'])
    missing=[]
    if operation=='remove':
        if not task.removed(part):
            c=task.connections
            if part=='roller' and c.roller_catch:missing.append('滚筒卡钩仍约束近端')
            if part=='roller' and c.engaged[part]:missing.append('另一端轴座仍啮合')
            if part=='end_cap' and c.engaged[part]:missing.append('端盖仍啮合轴端')
            if part=='scraper' and c.scraper_catch:missing.append('刮条按扣仍约束')
            if part=='scraper' and c.engaged[part]:missing.append('刮条导向仍啮合')
            if part=='water_tank_lid' and c.engaged[part]:missing.append('箱盖翻扣仍闭合')
            if not missing:missing.append('目标尚未达到完整拆离净空')
        if not (contacts.get('grasped') or contacts.get('support')):missing.append('目标缺少稳定夹持或支撑')
        if task.pose(part)[2]<=.395:missing.append('目标位置低于工作面判据')
        if aligned['linear_speed_m_s']>=.08:missing.append('目标尚未静稳')
    else:
        if not task.mounted(part):missing.append('尚未完成对齐、插入或机械闭锁')
        if contacts.get('grasped'):missing.append('安装后尚未松开夹爪')
        if aligned['linear_speed_m_s']>=.02 or aligned['angular_speed_rad_s']>=.1:missing.append('目标尚未静稳')
    if evidence<task.config['quality']['grasp_evidence_s']:missing.append('有效夹持接触时长不足')
    if not task.success and not reasons and not missing:missing.append('有效完成状态未保持足够时间')
    return {'success':bool(task.success),'quality_failures':quality,'unmet_conditions':missing,
            'summary_cn':'通过新版判据' if task.success else '；'.join(reasons+missing),
            'alignment':aligned,'grasp_evidence_seconds':evidence,'target_contact':contacts,
            'connections':task.connections.metrics,'max_tank_tilt_deg':task.maximum_tank_tilt}


def replay_episode(directory,task=None,frame_hook=None,initial_hook=None):
    directory=Path(directory)
    expected=json.loads((directory/'result.json').read_text())
    actions=json.loads((directory/'actions.json').read_text())
    task=task or ContactDualYamTask();task.frame_hook=None;task.reset_case(expected['case'])
    if initial_hook:initial_hook(task)
    part=expected['case'].rsplit('_',1)[0]
    events=[];rejected=[];seen_quality=set();was_grasped=False;action_index=-1
    def hook():
        nonlocal seen_quality,was_grasped
        new=task.quality_failures-seen_quality
        for flag in sorted(new):events.append({'time_s':float(task.data.time),'kind':'quality_failure','value':flag,'action_index':action_index})
        seen_quality|=new
        grasped=task.contact_state.get(part,{}).get('grasped',False)
        if grasped!=was_grasped:
            events.append({'time_s':float(task.data.time),'kind':'target_grasp_contact','value':grasped,'action_index':action_index})
            was_grasped=grasped
        if frame_hook:frame_hook(task,action_index,events)
    task.frame_hook=hook
    try:
        for action_index,action in enumerate(actions):
            args={k:v for k,v in action.items() if k not in ('time','command')}
            try:
                if action['command']=='move':task.move(**args)
                elif action['command'] in ('release','latch'):getattr(task,action['command'])(**args)
                else:raise ValueError('Unsupported physical action')
            except (ValueError,TypeError,KeyError) as exc:
                rejected.append({'index':action_index,'command':action['command'],'error':str(exc)})
                events.append({'time_s':float(task.data.time),'kind':'rejected_action','value':action['command'],'action_index':action_index})
    finally:task.frame_hook=None
    final=task.observation()
    errors={name:float(np.max(np.abs(np.array(p['pose'])-task.pose(name)))) for name,p in expected['final']['parts'].items()}
    saved=np.load(directory/'trajectory.npz')
    qpos_error=float(np.max(np.abs(saved['qpos'][-1]-task.data.qpos)))
    ctrl_error=float(np.max(np.abs(saved['ctrl'][-1]-task.data.ctrl)))
    eq_match=bool(np.array_equal(saved['eq_active'][-1],task.data.eq_active))
    result={'episode':expected['episode'],'case':expected['case'],'recorded_success':expected['success'],
        'replay_success':bool(task.success),'outcome_matches':expected['success']==task.success,
        'max_part_pose_error':max(errors.values()),'max_qpos_error':qpos_error,'max_ctrl_error':ctrl_error,
        'eq_active_matches':eq_match,'quality_matches':expected['final']['quality_failures']==final['quality_failures'],
        'simulation_seconds':float(task.data.time),'warnings':int(task.data.warning.number.sum()),
        'rejected_actions':rejected,'events':events,'diagnosis':diagnosis(task),
        'actions_sha256':hashlib.sha256((directory/'actions.json').read_bytes()).hexdigest()}
    result['verified']=bool(result['outcome_matches'] and result['quality_matches'] and eq_match and
                            max(qpos_error,ctrl_error,max(errors.values()))<1e-6)
    if not result['verified']:raise RuntimeError(f'Replay diverged: {directory.name}')
    return result
