"""One-time extraction of legacy tuning; never imported at runtime."""
from pathlib import Path
import copy
import hashlib
import json
import shutil
import yaml
ROOT = Path(__file__).resolve().parents[1]
OLD = Path('/home/tinker/tk25_ws/src/tk26_navigation/src/navigation_bringup')
CFG = ROOT/'src/navigation_config'
def write(name, data):
    p = CFG/name
    if p.exists(): raise FileExistsError(p)
    p.write_text(yaml.safe_dump(data, sort_keys=False))
dwb = yaml.safe_load((OLD/'params/nav2_dwb_params.yaml').read_text())
mppi = yaml.safe_load((OLD/'params/nav2_params.yaml').read_text())
common = copy.deepcopy(dwb)
for k in ['slam_toolbox', 'amcl', 'map_server', 'map_saver', 'robot_state_publisher']:
    common.pop(k, None)
cs = common['controller_server']['ros__parameters']
for k in ['FollowPath', 'DWBTracker', 'Tracking', 'TrackingCruise']: cs.pop(k, None)
cs['controller_plugins'] = ['FollowPath']
cs['goal_checker_plugins'] = ['general_goal_checker']
checker = cs.pop('tracking_goal_checker')
keys = ['FollowPath', 'controller_frequency', 'failure_tolerance',
        'min_x_velocity_threshold', 'min_y_velocity_threshold', 'min_theta_velocity_threshold',
        'progress_checker', 'general_goal_checker']
for k in keys: cs.pop(k, None)
def tokenize(x):
    if isinstance(x, dict):
        for k,v in x.items():
            if k == 'use_sim_time': x[k] = False
            elif k in ['robot_base_frame','base_frame_id','base_link_frame']: x[k] = '${base_frame}'
            elif k in ['odom_frame_id','odom_frame']: x[k] = '${odom_frame}'
            elif k in ['global_frame_id','map_frame']: x[k] = '${map_frame}'
            elif k == 'global_frame': x[k] = '${odom_frame}' if v == 'odom' else '${map_frame}'
            elif k == 'odom_topic': x[k] = '${odom_topic}'
            elif k == 'scan_topic' or (k == 'topic' and v == '/scan'): x[k] = '${scan_topic}'
            elif k == 'footprint': x[k] = '${footprint}'
            elif k == 'goal_updater_topic': x[k] = 'goal_update'
            elif isinstance(v,str) and '$(find-pkg-share navigation_bringup)' in v:
                x[k] = v.replace('$(find-pkg-share navigation_bringup)', '${bringup_share}')
            else: tokenize(v)
    elif isinstance(x,list):
        for v in x: tokenize(v)
tokenize(common)
common['bt_navigator']['ros__parameters']['goal_updater_topic'] = 'goal_update'
for name in ['local_costmap','global_costmap']:
    cm = common[name][name]['ros__parameters']
    cm.pop('robot_model_type', None)
    cm['always_send_full_costmap'] = True
write('config/nav2.yaml',common)
for name,src in [('dwb',dwb),('mppi',mppi)]:
    write('config/controllers/'+name+'.yaml', {'controller_server': {'ros__parameters':
          {k:src['controller_server']['ros__parameters'][k] for k in keys}}})
tracking = {'controller_plugins':['FollowPath','Tracking','TrackingCruise'],
            'goal_checker_plugins':['general_goal_checker','tracking_goal_checker'],
            'tracking_goal_checker':checker}
for k in ['Tracking','TrackingCruise']:
    tracking[k] = dwb['controller_server']['ros__parameters'][k]
write('config/features/tracking.yaml',{'controller_server':{'ros__parameters':tracking}})
loc = {k:dwb[k] for k in ['amcl','map_server']}
tokenize(loc)
write('config/localization.yaml',loc)
ekf = yaml.safe_load((OLD/'params/ekf.yaml').read_text())
for k in ['kissicp','kissicp_config']: ekf['ekf_filter_node']['ros__parameters'].pop(k,None)
tokenize(ekf)
ekf['ekf_filter_node']['ros__parameters']['process_noise_covariance'] = [
    float(v) for v in ekf['ekf_filter_node']['ros__parameters']['process_noise_covariance']]
ekf['ekf_filter_node']['ros__parameters'].update(odom0='${raw_odom_topic}',world_frame='${odom_frame}')
write('config/ekf.yaml',ekf)
for p in (OLD/'behavior_trees').glob('*.xml'):
    dst=ROOT/'src/navigation_bringup/behavior_trees'/p.name
    if dst.exists(): raise FileExistsError(dst)
    shutil.copy2(p,dst)
for pkg in ['navigation_bringup','navigation_config']:
    shutil.copy2(OLD/'LICENSE',ROOT/'src'/pkg/'LICENSE')
manifest={str(p.relative_to(OLD)):hashlib.sha256(p.read_bytes()).hexdigest()
          for p in [OLD/'params/nav2_params.yaml',OLD/'params/nav2_dwb_params.yaml',
                    OLD/'params/ekf.yaml',*(OLD/'behavior_trees').glob('*.xml')]}
(ROOT/'docs/reference_checksums.json').write_text(json.dumps(manifest,indent=2)+'\n')
print('Extracted tuning and public BTs; legacy workspace untouched.')

