"""LM Studio VLM client supporting both LM Link remote hosts (V8 policy) and explicit local models.
Never unloads existing models and never silently switches to local CPU."""

import ast
import base64
import http.client
import json
from pathlib import Path
import subprocess
import time
from urllib.parse import urlparse

import cv2
import psutil

LISTS = (
    "upper_features",
    "accessories",
    "carried_items",
    "visible_body_parts",
    "uncertain_features",
)
SCALARS = ("upper_color", "upper_type", "inner_color", "lower_color", "lower_type", "posture")
POSES = ("standing", "sitting", "crouching", "lying", "unknown")
PROMPT = """Describe only the central visible person's clothing, objects and posture.
Return only one compact JSON object. Use short English terms. Do not guess hidden parts.
Separate outer garment from inner garment. Look for small details and carried items.
Do not identify people or infer demographics. For missing evidence use "unknown" or [].
posture is one of standing, sitting, crouching, lying, unknown.
Required schema: {"upper_color":"","upper_type":"","upper_features":[],"inner_color":"",
"lower_color":"","lower_type":"","accessories":[],"carried_items":[],"posture":"",
"visible_body_parts":[],"uncertain_features":[]}"""

# V8 production prompt (person_only_from_fixed9_v5_no_view_angle_body_visible_only)
V8_PERSON_PROMPT = """Fast PERSON-ONLY attribute JSON extractor.
Input: cropped image with one main person.
Output: compact valid JSON only. No markdown. No text.

Extract ONLY person visual attributes.
Do NOT extract bags, carried items, suitcases, umbrellas, phones, bottles, or other objects.
Do NOT add an items field.
Do NOT add view_angle.

unknown=unclear. none=clearly absent. confidence=high/medium/low.
All attributes under person/head/par_attributes must be {"value":X,"confidence":C}.
visibility.body_visible is a raw string.

Schema:
{
 "person":{
  "apparent_age":{"value":"child/teen/young_adult/adult/middle_aged/senior/unknown","confidence":"high/medium/low"},
  "apparent_gender":{"value":"male/female/unknown","confidence":"high/medium/low"},
  "hair":{"value":"short/medium/long/unknown","confidence":"high/medium/low"}
 },
 "head":{
  "headwear_type":{"value":"none/cap/hat/hood/helmet/unknown","confidence":"high/medium/low"}
 },
 "par_attributes":{
  "upper_color":{"value":"black/white/gray/grey/dark/light-blue/blue/navy/beige/tan/khaki/brown/green/olive/cream/pink/red/yellow/unknown","confidence":"high/medium/low"},
  "upper_secondary_color":{"value":"black/white/gray/grey/dark/light-blue/blue/navy/beige/tan/khaki/brown/green/olive/cream/pink/red/yellow/unknown","confidence":"high/medium/low"},
  "upper_pattern":{"value":"solid/striped/plaid/graphic/floral/color_block/unknown","confidence":"high/medium/low"},
  "upper_type":{"value":"hoodie/jacket/coat/sweater/sweatshirt/shirt/t-shirt/t_shirt/vest/cardigan/polo_shirt/unknown","confidence":"high/medium/low"},
  "lower_color":{"value":"black/white/gray/grey/dark/light-blue/blue/navy/beige/tan/khaki/brown/green/olive/cream/pink/red/yellow/unknown","confidence":"high/medium/low"},
  "lower_secondary_color":{"value":"black/white/gray/grey/dark/light-blue/blue/navy/beige/tan/khaki/brown/green/olive/cream/pink/red/yellow/unknown","confidence":"high/medium/low"},
  "lower_pattern":{"value":"solid/striped/plaid/graphic/floral/color_block/unknown","confidence":"high/medium/low"},
  "lower_type":{"value":"pants/trousers/jeans/shorts/skirt/dress/unknown","confidence":"high/medium/low"}
 },
 "visibility":{
  "body_visible":"full_body/upper_body/partial_body/face_only/unknown"
 }
}"""


def legacy_prompt(source):
    for stmt in ast.parse(Path(source).read_text()).body:
        if (
            isinstance(stmt, ast.Assign)
            and getattr(stmt.targets[0], "id", "") == "MS2_PERSON_PROMPT"
        ):
            return (
                ast.literal_eval(stmt.value.func.value).strip()
                if isinstance(stmt.value, ast.Call)
                else ast.literal_eval(stmt.value)
            )
    raise ValueError("MS2_PERSON_PROMPT がありません")


_LMS_PS_CACHE = {"ts": 0.0, "models": None}
LMS_PS_CACHE_TTL_SEC = 30.0


def invalidate_model_cache():
    _LMS_PS_CACHE["ts"] = 0.0
    _LMS_PS_CACHE["models"] = None


def _list_loaded_lms_models(*, refresh=False):
    now = time.monotonic()
    if (not refresh and _LMS_PS_CACHE["models"] is not None
            and (now - _LMS_PS_CACHE["ts"]) <= LMS_PS_CACHE_TTL_SEC):
        return _LMS_PS_CACHE["models"]
    cli = Path.home() / ".lmstudio/bin/lms"
    models = json.loads(subprocess.check_output([str(cli), "ps", "--json"], timeout=12))
    _LMS_PS_CACHE["ts"] = now
    _LMS_PS_CACHE["models"] = models
    return models


def resolve_model(identifier, *, allow_remote=True, models=None):
    """Resolve an already-loaded Gemma vision model from LM Studio (LM Link remote or local).

    Does NOT load or unload any model, and does NOT silently fall back to a local CPU model.
    """
    if not identifier:
        raise ValueError("Gemmaモデル識別子を指定してください")
    loaded = list(models) if models is not None else _list_loaded_lms_models()
    exact = [m for m in loaded if m.get("identifier") == identifier]
    if not exact:
        exact = [
            m
            for m in loaded
            if m.get("modelKey") == identifier or m.get("indexedModelIdentifier") == identifier
        ]
    vision_rows = [
        m
        for m in exact
        if m.get("vision") and "gemma" in str(m.get("modelKey", "")).lower()
    ]
    if not allow_remote:
        vision_rows = [m for m in vision_rows if m.get("deviceIdentifier", "missing") is None]
    if len(vision_rows) != 1:
        if not exact:
            raise ValueError(
                f"ロード済みのGemma画像モデルが見つかりません: {identifier} "
                "(LM Linkで対象端末のvision対応Gemmaをロードしてください。ローカルCPUへ自動切替はしません)"
            )
        if not any(m.get("vision") for m in exact):
            raise ValueError(
                f"指定モデル {identifier} は vision=false のため画像推論に使用できません "
                "(vision=true の端末/モデルを指定してください)"
            )
        if not allow_remote and any(m.get("deviceIdentifier") is not None for m in exact):
            raise ValueError("ローカルでロード済みのGemma画像モデルだけ利用できます")
        raise ValueError(
            f"指定識別子 {identifier} に一致するGemma画像モデルが一意ではありません ({len(vision_rows)}件)"
        )
    return vision_rows[0]


def local_model(identifier, *, allow_remote=True, models=None):
    """Backward-compatible entry point. Now supports LM Link remote models by default (V8 policy)."""
    return resolve_model(identifier, allow_remote=allow_remote, models=models)


def prepare(image, box, margin, side):
    h, w = image.shape[:2]
    if margin is not None:
        a, b, c, d = map(int, box[:4])
        dx, dy = int((c - a) * margin), int((d - b) * margin)
        image = image[max(0, b - dy) : min(h - 1, d + dy), max(0, a - dx) : min(w - 1, c + dx)]
    h, w = image.shape[:2]
    if side and max(h, w) > side:
        scale = side / max(h, w)
        image = cv2.resize(
            image, (max(1, int(w * scale)), max(1, int(h * scale))), interpolation=cv2.INTER_AREA
        )
    return image


def valid(data):
    return (
        isinstance(data, dict)
        and set(data) == set(SCALARS + LISTS)
        and all(isinstance(data.get(k), str) and data[k].strip() for k in SCALARS)
        and data["posture"] in POSES
        and all(
            isinstance(data.get(k), list) and all(isinstance(x, str) for x in data[k])
            for k in LISTS
        )
    )


def v8_to_care_features(obj):
    """Map V8 PERSON_PROMPT JSON output into care-patrol 11-key dict for side-by-side accuracy checks."""
    if not isinstance(obj, dict):
        return None
    par = obj.get("par_attributes")
    if not isinstance(par, dict):
        return None

    def _val(d, k):
        v = d.get(k)
        if isinstance(v, dict):
            v = v.get("value")
        s = str(v or "unknown").strip()
        return s if s else "unknown"

    pat = _val(par, "upper_pattern")
    sec = _val(par, "upper_secondary_color")
    feats = [x for x in (pat, sec) if x not in ("unknown", "none", "solid", "")]
    head = obj.get("head") if isinstance(obj.get("head"), dict) else {}
    hw = _val(head, "headwear_type")
    acc = [hw] if hw not in ("unknown", "none", "") else []
    vis = obj.get("visibility") if isinstance(obj.get("visibility"), dict) else {}
    bv = str(vis.get("body_visible") or "unknown").strip()
    return dict(
        upper_color=_val(par, "upper_color"),
        upper_type=_val(par, "upper_type"),
        upper_features=feats,
        inner_color="unknown",
        lower_color=_val(par, "lower_color"),
        lower_type=_val(par, "lower_type"),
        accessories=acc,
        carried_items=[],
        posture="unknown",
        visible_body_parts=[bv] if bv and bv != "unknown" else [],
        uncertain_features=[],
    )


def decode(raw):
    try:
        obj = json.loads(raw)
        return obj, isinstance(obj, dict)
    except ValueError:
        lines = raw.strip().splitlines()
        if len(lines) > 2 and lines[0].lower() in ("```json", "```") and lines[-1] == "```":
            try:
                return json.loads("\n".join(lines[1:-1])), False
            except ValueError:
                pass
        return None, False


def _parse_endpoint(base_url):
    parsed = urlparse(base_url if "://" in base_url else f"http://{base_url}")
    host = parsed.hostname or "127.0.0.1"
    port = parsed.port or (443 if parsed.scheme == "https" else 1234)
    path = parsed.path.rstrip("/")
    if not path.endswith("/v1"):
        path = (path + "/v1") if path else "/v1"
    return parsed.scheme or "http", host, port, path + "/chat/completions"


def infer(
    image,
    identifier,
    prompt=PROMPT,
    *,
    structured=True,
    max_tokens=None,
    base_url="http://127.0.0.1:1234",
    timeout=180,
    allow_remote=True,
    reasoning_effort="none",
):
    model = resolve_model(identifier, allow_remote=allow_remote)
    model_id = model.get("identifier") or identifier

    total_start = time.perf_counter()
    ok, buf = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 90])
    if not ok:
        raise ValueError("JPEG encoding failed")
    b64 = base64.b64encode(buf).decode()
    encode_ms = (time.perf_counter() - total_start) * 1000.0

    content = [
        dict(type="text", text=prompt),
        dict(
            type="image_url",
            image_url=dict(url="data:image/jpeg;base64," + b64),
        ),
    ]
    resolved_max_tokens = (
        int(max_tokens)
        if max_tokens is not None
        else (384 if prompt in (PROMPT, V8_PERSON_PROMPT) else 1200)
    )
    payload = dict(
        model=model_id,
        messages=[dict(role="user", content=content)],
        max_tokens=resolved_max_tokens,
        temperature=0,
        top_p=1,
    )
    if reasoning_effort is not None:
        payload["reasoning_effort"] = reasoning_effort
    if structured and prompt == PROMPT:
        props = {k: dict(type="string") for k in SCALARS}
        props["posture"]["enum"] = list(POSES)
        props.update({k: dict(type="array", items=dict(type="string")) for k in LISTS})
        schema = dict(
            type="object", properties=props, required=list(props), additionalProperties=False
        )
        payload["response_format"] = dict(
            type="json_schema", json_schema=dict(name="apparel", strict=True, schema=schema)
        )
        content[0]["text"] += (
            " Report visible shape and color of objects, avoid guessing their use."
            " If fine details are unclear, use uncertain_features."
        )

    scheme, host, port, req_path = _parse_endpoint(base_url)
    conn_cls = http.client.HTTPSConnection if scheme == "https" else http.client.HTTPConnection
    conn = conn_cls(host, port, timeout=timeout)
    psutil.cpu_percent()
    before = psutil.virtual_memory().used
    http_start = time.perf_counter()
    try:
        conn.request(
            "POST",
            req_path,
            json.dumps(payload),
            {"Content-Type": "application/json"},
        )
        response = conn.getresponse()
        result = json.loads(response.read())
        if response.status != 200:
            invalidate_model_cache()
            raise RuntimeError(str(result.get("error", "LM Studio failure"))[:350])
    finally:
        conn.close()
    http_rtt_s = time.perf_counter() - http_start
    raw = result["choices"][0]["message"]["content"] or ""
    data, strict = decode(raw)
    total_s = time.perf_counter() - total_start

    quant = model.get("quantization")
    quant_name = quant.get("name") if isinstance(quant, dict) else str(quant or "unknown")
    dev_id = model.get("deviceIdentifier")
    return dict(
        seconds=total_s,
        http_rtt_s=http_rtt_s,
        encode_ms=round(encode_ms, 2),
        cpu_pct=psutil.cpu_percent(),
        memory_before=before,
        memory_after=psutil.virtual_memory().used,
        size=list(image.shape[1::-1]),
        identifier=model_id,
        model=model["modelKey"],
        quantization=quant_name,
        device_identifier=dev_id,
        is_remote_lm_link=dev_id is not None,
        max_tokens=resolved_max_tokens,
        usage=result.get("usage"),
        raw=raw,
        json_ok=strict,
        schema_ok=(
            (valid(data) if prompt == PROMPT else isinstance(data, dict))
            and result["choices"][0]["finish_reason"] == "stop"
        ),
        features=data if prompt == PROMPT else v8_to_care_features(data),
        raw_parsed=data,
        finish=result["choices"][0]["finish_reason"],
    )


def warmup(identifier, *, base_url="http://127.0.0.1:1234", allow_remote=True, structured=True):
    """Run one tiny dummy inference at startup to trigger LM Studio structured-schema compile."""
    import numpy as np
    dummy = np.zeros((64, 64, 3), dtype=np.uint8)
    return infer(
        dummy, identifier, prompt=PROMPT, structured=structured,
        max_tokens=128, base_url=base_url, allow_remote=allow_remote,
    )
