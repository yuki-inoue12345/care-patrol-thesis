"""Register this persistent checkout without editing any existing normal icon."""
from pathlib import Path
import subprocess

MARK = 'X-Care-Profile-C=true'


def install(script, folders):
    if any(c in str(script) for c in '\n"\\`$%'):
        raise ValueError('未対応のパス')
    entries = {}
    for key, name in [('launcher','ココちゃんLauncher2（介護接続）'), ('patrol','ココ介護（構成C）')]:
        for folder in folders:
            path = folder/('care-c-'+key+'.desktop')
            if path.is_symlink() or (path.exists() and MARK not in path.read_text().splitlines()):
                raise ValueError('既存アイコンを保護: '+str(path))
            entries[path] = (f'[Desktop Entry]\nType=Application\nName={name}\n'
                             f'Exec=/bin/bash "{script}" {key}\nIcon=applications-science\n'
                             f'Terminal=false\nCategories=Science;\n{MARK}\n')
    for path, text in entries.items():
        path.parent.mkdir(parents=True,exist_ok=True)
        path.write_text(text)
        path.chmod(0o755)
        print(path)


if __name__ == '__main__':
    home = Path.home()
    dest = Path(subprocess.check_output(['xdg-user-dir','DESKTOP'],text=True).strip())
    if not dest.is_absolute() or dest == home:
        raise SystemExit('XDGデスクトップが未設定です')
    install(Path(__file__).resolve().with_name('site_start.sh'), [home/'.local/share/applications', dest])
