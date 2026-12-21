"""Local LM Studio only. No discovery or automatic loading of remote models."""

import ast
import base64
import http.client
import json
from pathlib import Path
import subprocess
import time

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


def local_model(identifier):
    cli = Path.home() / ".lmstudio/bin/lms"
    models = json.loads(subprocess.check_output([str(cli), "ps", "--json"], timeout=12))
    rows = [m for m in models if m.get("identifier") == identifier]
    if (
        len(rows) != 1
        or rows[0].get("deviceIdentifier", "missing") is not None
        or not rows[0].get("vision")
        or "gemma" not in rows[0]["modelKey"].lower()
    ):
        raise ValueError("ローカルでロード済みのGemma画像モデルだけ利用できます")
    return rows[0]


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


def infer(image, identifier, prompt=PROMPT, *, structured=True):
    model = local_model(identifier)
    ok, buf = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 90])
    if not ok:
        raise ValueError("JPEG encoding failed")
    content = [
        dict(type="text", text=prompt),
        dict(
            type="image_url",
            image_url=dict(url="data:image/jpeg;base64," + base64.b64encode(buf).decode()),
        ),
    ]
    payload = dict(
        reasoning_effort="none",
        model=identifier,
        messages=[dict(role="user", content=content)],
        max_tokens=384 if prompt == PROMPT else 1200,
        temperature=0,
        top_p=1,
    )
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
    conn = http.client.HTTPConnection("127.0.0.1", 1234, timeout=180)
    psutil.cpu_percent()
    before = psutil.virtual_memory().used
    start = time.perf_counter()
    try:
        conn.request(
            "POST",
            "/v1/chat/completions",
            json.dumps(payload),
            {"Content-Type": "application/json"},
        )
        response = conn.getresponse()
        result = json.loads(response.read())
        if response.status != 200:
            raise RuntimeError(str(result.get("error", "LM Studio failure"))[:350])
    finally:
        conn.close()
    raw = result["choices"][0]["message"]["content"] or ""
    data, strict = decode(raw)
    return dict(
        seconds=time.perf_counter() - start,
        cpu_pct=psutil.cpu_percent(),
        memory_before=before,
        memory_after=psutil.virtual_memory().used,
        size=list(image.shape[1::-1]),
        model=model["modelKey"],
        quantization=model["quantization"]["name"],
        raw=raw,
        json_ok=strict,
        schema_ok=valid(data) and result["choices"][0]["finish_reason"] == "stop",
        features=data,
        finish=result["choices"][0]["finish_reason"],
    )
