"""Optional Launcher2 entry point. Leave the normal launcher and alias file intact."""
import argparse
import json
from pathlib import Path
import sys

import yaml

from care_profile_c import BASE, DRIVER, NAV, LOCK, candidate, check_inputs, digest, fragment, require

PRESET = '実機基本（介護）'
ITEMS = [DRIVER, *BASE[1:]]
LABELS = {DRIVER: 'Roboteq（介護）', NAV: 'Nav2（介護低速）'}


def additions(root, overlay, profile):
    driver, nav, details = check_inputs(root, json.loads(LOCK.read_text()))
    report = json.loads((profile/'review.json').read_text())
    require(all(report.get(k) == v for k, v in details.items())
            and report.get('motion_authorized') is False and report.get('launch_enabled') is False,
            '未承認候補の生成記録が一致しません')
    d, n = candidate(driver, nav)
    hashes = {}
    for name, value in [('roboteq.yaml', d), ('params/real/nav2.yaml', n)]:
        path = profile/name
        require(path.read_bytes() == yaml.safe_dump(value, sort_keys=False).encode(), f'設定差分あり: {name}')
        hashes[name] = digest(path)
    require(all(report['sha256'].get(k) == v for k, v in hashes.items()), '生成物ハッシュ不一致')
    text = fragment(root, overlay, profile, hashes)
    require((profile/'care.aliases.preview').read_text() == text, '起動項目が変更されています')
    env = f'source {root}/bash/activate_koko_env.sh'
    src = f'{env} && cd {root} && source {root}/install/setup.bash'
    result = {}
    for line in text.splitlines():
        if line.startswith('alias '):
            name, command = line[6:].split('=', 1)
            prefix, rest = command[1:-1].split(' && ', 1)
            result[name] = {'koko_src': src, 'koko_env': env}[prefix] + ' && ' + rest
    require(set(result) == set(LABELS), '介護用項目不足')
    return result


def extend(base, commands, reason):
    class CareLauncher(base):
        def load_aliases(self):
            super().load_aliases()
            require(set(BASE) <= self.button_map.keys() and not self.button_map.keys() & LABELS.keys(),
                    '実機基本が未登録または介護用項目が重複しています')
            layout, group = self.add_group('ココ介護')
            for name, label in LABELS.items():
                self.add_button(layout, name, commands.get(name, 'false'), label, group)
                button = self.button_map[name]
                button.setEnabled(False)
                button.setToolTip(reason)
            self.add_preset_button(PRESET, ITEMS)
            preset = self.preset_layout.itemAt(self.preset_layout.count()-1).widget()
            preset.setEnabled(False)
            preset.setToolTip(reason)

        def launch_preset(self, name, items):
            # A blocked first item must never start the five remaining devices.
            if name != PRESET and not set(items).intersection(LABELS):
                super().launch_preset(name, items)

    return CareLauncher


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('root', 'overlay', 'profile'):
        parser.add_argument('--'+key, type=Path, required=True)
    args = parser.parse_args()
    root = args.root.resolve()
    # Do not import a different Launcher2 when the configuration has drifted.
    for name, expected in json.loads(LOCK.read_text())['renya_files'].items():
        if not name.startswith('params/'):
            require(digest(root/name) == expected, name)
    sys.path.insert(0, str(root/'other_programs/sirius_launcher'))
    import sirius_launcher
    try:
        commands = additions(root, args.overlay.resolve(), args.profile.resolve())
        reason = '構成Cの確認用。実機承認と車輪校正の確認待ち'
    except (OSError, ValueError, KeyError, yaml.YAMLError) as exc:
        commands, reason = {}, str(exc)
    sirius_launcher.RobotLauncher = extend(sirius_launcher.RobotLauncher, commands, reason)
    sirius_launcher.main()
