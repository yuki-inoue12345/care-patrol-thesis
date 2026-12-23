"""Generate the pinned phrase from a running local VOICEVOX engine. No playback."""
import hashlib
import http.client
from pathlib import Path
from urllib.parse import urlencode

from .interaction import PROMPT_HASH


def post(path, data=b''):
    conn = http.client.HTTPConnection('127.0.0.1', 50021, timeout=30)
    try:
        conn.request('POST',path,data,{'Content-Type':'application/json'})
        response = conn.getresponse()
        if response.status != 200:
            raise RuntimeError(response.status)
        return response.read()
    finally:
        conn.close()


if __name__ == '__main__':
    query = post('/audio_query?'+urlencode(dict(text='どうされましたか？',speaker=3)))
    wav = post('/synthesis?speaker=3',query)
    if hashlib.sha256(wav).hexdigest()!=PROMPT_HASH:
        raise ValueError('合成結果不一致。再審査が必要です')
    path = Path.home()/'.local/share/care-corridor/prompt.wav'
    path.parent.mkdir(mode=0o700,parents=True,exist_ok=True)
    with path.open('xb') as f:
        f.write(wav)
    print('VOICEVOX:ずんだもん',path)
