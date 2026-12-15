#!/usr/bin/env python3
"""ココ介護: 起動プロファイル生成候補。実機起動なし。"""
import argparse
import copy
import hashlib
import json
import math
import re
import shlex
from pathlib import Path
import tempfile
import yaml

BASE = (
    'koko_roboteq', 'koko_velodyne',
    'koko_hokuyo', 'koko_imu',
    'koko_sf_real', 'koko_twist_mux'
)
EXTRA = ('koko_nav2_real', 'koko_rviz_real')

def require(ok, message):
    if not ok:
        raise ValueError(message)

def load(path):
    return yaml.safe_load(path.read_text())

def params(doc, node):
    return doc[node]['ros__parameters']

def candidate(driver, nav):
    d, n = copy.deepcopy(driver), copy.deepcopy(nav)
    p = params(d, 'roboteq_ros2_driver')
    wheel = p['wheel_circumference']
    require(
        type(wheel) in (int,float)
        and math.isfinite(wheel) and wheel > 0,
        '車輪周長が不正'
    )
    p['drive_diagnostics_active_queries'] = False

    c = params(n, 'controller_server')['FollowPath']
    s = params(n, 'velocity_smoother')
    limits = (c['vx_max'], c['vx_min'], c['wz_max'])
    hi, lo = s['max_velocity'], s['min_velocity']

    require(
        len(hi) == len(lo) == 3
        and hi[1] == lo[1] == 0,
        'velocity_smoother構成不一致'
    )
    require(
        all(type(v) in (int,float) and math.isfinite(v)
            for v in (*limits,*hi,*lo)),
        '速度設定不正'
    )
    require(
        limits[0] > 0 and limits[1] <= 0
        and limits[2] > 0 and hi[0] > 0
        and lo[0] <= 0 and hi[2] > 0 and lo[2] <= 0,
        '速度制限不正'
    )
    c.update(
        vx_max=min(limits[0],.15),
        vx_min=max(limits[1],-.15),
        wz_max=min(limits[2],.9)
    )
    s['max_velocity'] = [
        min(hi[0],.15),0.,min(hi[2],.9)
    ]
    s['min_velocity'] = [
        max(lo[0],-.15),0.,max(lo[2],-.9)
    ]
    return d,n

def diff(a,b,prefix=''):
    if isinstance(a,dict) and isinstance(b,dict):
        result = {}
        for k in sorted(a.keys() | b.keys()):
            result.update(diff(
                a.get(k),b.get(k),prefix+str(k)+'.'
            ))
        return result
    return {} if a == b else {
        prefix.rstrip('.'):[a,b]
    }

def read_aliases(path):
    src = path.read_text()
    m = re.search(
        r'^# PRESET: 実機基本\s*\n# PRESET_ITEMS: ([^\n]+)',
        src,re.M
    )
    require(
        m is not None
        and tuple(m[1].strip().split(',')) == BASE,
        '実機基本プリセット変更あり'
    )
    aliases = {}
    for name in BASE+EXTRA:
        found = re.findall(
            r"^alias "+re.escape(name)+r"='([^'\n]+)'\s*$",
            src,re.M
        )
        require(len(found)==1,'起動項目不一致: '+name)
        aliases[name] = found[0]
    return aliases

def plan(root,trial,out,aliases):
    q = lambda p: shlex.quote(str(p))
    result = dict(aliases)

    old = (
        'koko_src && ros2 launch robotbase_bringup '
        'roboteq.launch.py pub_odom_tf:=false '
        'tf_prefix:=${ROBOTBASE_TF_PREFIX}'
    )
    require(
        result['koko_roboteq']==old,
        '通常Roboteq起動経路変更あり'
    )
    require(
        'nav2_bringup_real.sh' in result['koko_nav2_real'],
        '通常Nav2起動経路変更あり'
    )
    result['koko_roboteq'] = old.replace(
        '&& ros2 launch',
        '&& source '+q(trial/'ws/install/local_setup.bash')
        +' && ros2 launch',1
    )+' params_file:='+q(out/'roboteq.yaml')

    result['koko_nav2_real'] = (
        'koko_src && ros2 launch robotbase_bringup '
        'nav2.launch.py use_sim_time:=false '
        'localization:=amcl map:='
        +q(root/'maps_waypoints/maps/15F-0821.yaml')
        +' tf_prefix:=${ROBOTBASE_TF_PREFIX}'
        +' odom_topic:=/odom/filtered params_file:='
        +q(out/'nav2.yaml')
    )
    return result

def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--prepare',action='store_true')
    a = ap.parse_args()

    home = Path.home()
    root = home/'robotbase_ws_renya'
    trial = home/'roboteq-diagnostic-trial.EZSWdo'
    paths = [
        root/'params/real/roboteq.yaml',
        root/'params/real/nav2.yaml',
        trial/'roboteq-trial.yaml',
        home/'Downloads/care_patrol_nav2_low_speed.yaml',
        root/'bash/bash_alias2.sh'
    ]
    before = {
        p:hashlib.sha256(p.read_bytes()).hexdigest()
        for p in paths
    }

    normal_d,normal_n,old_d,old_n = map(load,paths[:4])
    d,n = candidate(normal_d,normal_n)
    aliases = read_aliases(paths[4])

    require(
        (trial/'ws/install/local_setup.bash').is_file(),
        '修正版overlayなし'
    )
    require(
        (root/'maps_waypoints/maps/15F-0821.yaml').is_file(),
        '試験用地図なし'
    )

    state = home/'.local/state/care_patrol_app'
    out = state/'profile-preview'
    report = {
        'motion_authorized':False,
        'launch_enabled':False,
        'normal_to_candidate':{
            'roboteq':diff(normal_d,d),
            'nav2':diff(normal_n,n)
        },
        'previous_trial_to_candidate':{
            'roboteq':diff(old_d,d),
            'nav2':diff(old_n,n)
        },
        'commands_preview_only':plan(root,trial,out,aliases)
    }

    require(
        all(hashlib.sha256(p.read_bytes()).hexdigest()==h
            for p,h in before.items()),
        '読み取り中に元設定が変更された'
    )

    if a.prepare:
        state.mkdir(parents=True,exist_ok=True,mode=0o700)
        out = Path(tempfile.mkdtemp(
            prefix='profile_',dir=state
        ))
        report['commands_preview_only'] = plan(
            root,trial,out,aliases
        )
        for name,value in [('roboteq.yaml',d),('nav2.yaml',n)]:
            (out/name).write_text(yaml.safe_dump(
                value,sort_keys=False,allow_unicode=True
            ))
        (out/'review.json').write_text(json.dumps(
            report,ensure_ascii=False,indent=2
        ))
        print('候補保存先:',out)

    print(json.dumps(report,ensure_ascii=False,indent=2))
    print('走行なし・承認なし・既存起動設定の変更なし')

if __name__=='__main__':
    main()
