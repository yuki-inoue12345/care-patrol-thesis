#!/usr/bin/env python3
"""介護用Launcher2 起動経路検証版。実機起動なし。"""
import argparse
import hashlib
import importlib
import json
from pathlib import Path
import shlex
import sys

from care_profile import (
    BASE, EXTRA, candidate, load,
    plan, read_aliases, require
)

def build(root, trial, profile):
    root, trial, profile = (
        p.resolve() for p in (root,trial,profile)
    )
    alias_path = root/'bash/bash_alias2.sh'

    inputs = [
        alias_path,
        root/'params/real/roboteq.yaml',
        root/'params/real/nav2.yaml',
        profile/'roboteq.yaml',
        profile/'nav2.yaml',
        profile/'review.json'
    ]

    before = {
        p:hashlib.sha256(p.read_bytes()).hexdigest()
        for p in inputs
    }

    report = json.loads(inputs[-1].read_text())

    require(
        report.get('launch_enabled') is False
        and report.get('motion_authorized') is False,
        '未承認候補のみ対応'
    )

    d,n = candidate(load(inputs[1]),load(inputs[2]))

    require(
        load(inputs[3]) == d
        and load(inputs[4]) == n,
        '設定候補が現在の通常設定と不一致'
    )

    aliases = read_aliases(alias_path)
    proposed = plan(root,trial,profile,aliases)

    require(
        report['commands_preview_only']==proposed,
        '起動候補不一致'
    )

    sys.path.insert(
        0,str(root/'other_programs/sirius_launcher')
    )

    try:
        parser=importlib.import_module('alias_parser')
        require(
            Path(parser.__file__).resolve()
            ==root/'other_programs/sirius_launcher/alias_parser.py',
            '別Launcher2のparserを検出'
        )
        groups,presets=parser.parse_bash_aliases(
            str(alias_path)
        )
    finally:
        sys.path.pop(0)

    require(
        [tuple(items) for name,items in presets
         if name=='実機基本']==[BASE],
        '実機基本の解析不一致'
    )

    found={}
    for items in groups.values():
        for name,cmd,_ in items:
            if name in BASE+EXTRA:
                require(name not in found,'重複: '+name)
                found[name]=cmd

    require(
        set(found)==set(BASE+EXTRA),
        '起動項目不足'
    )

    q=lambda p:shlex.quote(str(p))

    env='source '+q(root/'bash/activate_koko_env.sh')

    src=(
        env+' && cd '+q(root)
        +' && source '+q(root/'install/setup.bash')
    )

    def expand(cmd):
        for name,prefix in [
            ('koko_src',src),('koko_env',env)
        ]:
            if cmd.startswith(name+' && '):
                return prefix+cmd[len(name):]
        raise ValueError('未対応alias')

    for name in BASE+EXTRA:
        require(
            found[name]==expand(aliases[name]),
            '通常起動経路不一致: '+name
        )

    commands={
        k:expand(proposed[k]) for k in BASE+EXTRA
    }

    require(
        {k for k in commands
         if commands[k]!=found[k]}
        =={'koko_roboteq','koko_nav2_real'},
        '変更範囲不一致'
    )

    require(
        all(hashlib.sha256(p.read_bytes()).hexdigest()==h
            for p,h in before.items()),
        '読み取り中に設定変更'
    )

    return commands

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--profile',required=True,type=Path)
    a=p.parse_args()

    h=Path.home()

    commands=build(
        h/'robotbase_ws_renya',
        h/'roboteq-diagnostic-trial.EZSWdo',
        a.profile
    )

    print(json.dumps({
        'launch_enabled':False,
        'commands':commands
    },ensure_ascii=False,indent=2))

    print('8項目解析OK')
    print('変更はRoboteq/Nav2のみ')
    print('走行なし')

if __name__=='__main__':
    main()
