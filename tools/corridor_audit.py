"""Read-only connection report for a physically isolated low-speed site session."""
import json
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'desktop'))
from external_patrol import selection, live_audit
from site_audit import current_session, observe
from site_runtime import check_limits


def main(mp, route):
    folder = Path.home()/'.local/state/care-corridor'/str(time.time_ns())
    folder.mkdir(mode=0o700, parents=True)
    report = {}
    try:
        choice = selection(mp, route, False)
        report.update(live_audit(choice['plan'], Path(choice['map']), 5))
        report['low_speed_session'] = current_session(choice)
        report['low_speed_limits'] = check_limits(report['driver'],report['controller'],report['smoother'])
        observe(report, choice)
        report['files_unchanged'] = choice == selection(mp, route, False)
        print(json.dumps(report['checks'], ensure_ascii=False, indent=2))
        print('低速セッション',report['low_speed_session'],'設定照合',report['low_speed_limits'])
    except Exception as exc:
        report['error'] = repr(exc)
        raise
    finally:
        report['motion_authorized'] = False
        (folder/'audit.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
        print(folder,'監査記録のみ。走行不可')


if __name__ == '__main__':
    main(*sys.argv[1:])
