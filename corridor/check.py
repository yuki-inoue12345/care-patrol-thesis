"""Non-driving checks. No ROS initialization, capture, playback or device changes."""
import argparse
import json
from pathlib import Path
import shutil
import sys
import tempfile

from .interaction import anker, prompt
from .speech import model_path, process


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--asr-dir', type=Path, default=Path.home()/'.local/share/care-corridor/asr')
    parser.add_argument('--model', choices=['base','small'], default='small')
    parser.add_argument('--input', choices=['raw','adaptive'], default='raw')
    parser.add_argument('--gemma', help='loaded local LM Studio identifier')
    parser.add_argument('--wav', type=Path, help='existing 20 s mono 16 kHz PCM16 for offline processing')
    parser.add_argument('--out', type=Path, default=Path.home()/'.local/state/care-corridor')
    args = parser.parse_args()
    cfg = vars(args)
    if args.wav:
        args.out.mkdir(mode=0o700, parents=True, exist_ok=True)
        folder = Path(tempfile.mkdtemp(dir=args.out))
        print(folder)
        shutil.copyfile(args.wav,folder/'audio.wav')
        result = process(folder,cfg,lambda title,**kw:print(title))
        print(json.dumps(result,ensure_ascii=False))
        return int(bool(result['errors']))

    def mic():
        from vision_lab.dark_devices import sources
        return anker(sources())

    checks = dict(Anker=mic, prompt=prompt, player=lambda:shutil.which('cvlc'),
                  weights=lambda:model_path(args.asr_dir,args.model),
                  cli=lambda:shutil.which(str(args.asr_dir/'whisper-cli')))
    from vision_lab import assessment, local_vlm
    checks['登録服装数'] = lambda:len(assessment.load())
    checks['Gemma'] = lambda:args.gemma and local_vlm.local_model(args.gemma)['modelKey']
    failed = False
    for name, test in checks.items():
        try:
            value = test()
            print(name,value or '未確認')
            failed |= not bool(value)
        except Exception as exc:
            print(name,repr(exc))
            failed = True
    print('走行不可。再生・録音・推論・停止性能は別確認')
    return int(failed)


if __name__ == '__main__':
    sys.exit(main())
