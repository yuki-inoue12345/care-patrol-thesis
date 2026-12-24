"""Read-only connection report for a Renya normal-Nav2 corridor session."""
import json
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'desktop'))
sys.path.insert(0, str(ROOT))
from external_patrol import selection, live_audit
from site_audit import observe
from corridor.policy import check_normal_nav2_limits, stop_geometry


def main(mp, route, corridor_cfg_path=None):
    folder = Path.home() / '.local/state/care-corridor' / str(time.time_ns())
    folder.mkdir(mode=0o700, parents=True)
    report = {}
    try:
        choice = selection(mp, route, False)
        report.update(live_audit(choice['plan'], Path(choice['map']), 5))
        observe(report, choice)
        report['files_unchanged'] = choice == selection(mp, route, False)
        report['normal_nav2_matches'] = bool(report['checks'].get('matches_renya_settings'))
        if corridor_cfg_path:
            cfg = json.loads(Path(corridor_cfg_path).read_text())
            report['corridor_geometry'] = stop_geometry(cfg)
            report['corridor_speed_matches_nav2'] = check_normal_nav2_limits(
                cfg, report.get('driver', {}), report.get('controller', {}), report.get('smoother', {})
            )
        print(json.dumps(report['checks'], ensure_ascii=False, indent=2))
        print('通常Nav2一致', report['normal_nav2_matches'],
              'corridor速度照合', report.get('corridor_speed_matches_nav2', '未指定'))
    except Exception as exc:
        report['error'] = repr(exc)
        raise
    finally:
        report['motion_authorized'] = False
        (folder / 'audit.json').write_text(json.dumps(report, ensure_ascii=False, indent=2))
        print(folder, '監査記録のみ。走行不可')


if __name__ == '__main__':
    main(*sys.argv[1:])
