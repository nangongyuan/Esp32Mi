#!/usr/bin/env python
"""Create the 巴法云 topics this firmware needs (type=1, MQTT).

    python tools/bemfa_topics.py --list      # just print the plan
    python tools/bemfa_topics.py             # create missing ones (uid from src/secrets.h)

The v1 endpoint accepts the account 私钥 alone (`{"code":0,"message":"OK"}`); the v2 API wants the
实名认证 secretID/secretKey pair as well, which this project does not use.

Topic naming rule: the last three characters decide what 米家 renders - 004 sensor, 006 switch.
Renaming a topic breaks that mapping; the *nickname* may be changed freely in the console.
"""
import argparse
import json
import pathlib
import re
import ssl
import sys
import urllib.request

ROOT = pathlib.Path(__file__).resolve().parent.parent
SECRETS = ROOT / "src" / "secrets.h"
API = "https://pro.bemfa.com/v1/createTopic"

# (topic, type, nickname)  type 1 = MQTT
TOPICS = [
    ("miwash1s004", 1, "桶1状态"),
    ("miwash1c006", 1, "桶1开关"),
    ("miwash2s004", 1, "桶2状态"),
    ("miwash2c006", 1, "桶2开关"),
    ("miwash3s004", 1, "桶3状态"),
    ("miwash3c006", 1, "桶3开关"),
    ("miwashdone006", 1, "洗涤完成"),
    ("mihomeme004", 1, "我在家"),
    ("mihomewife004", 1, "家人在家"),
    ("mihomekid004", 1, "孩子在家"),
]


def uid_from_secrets() -> str:
    text = SECRETS.read_text(encoding="utf-8", errors="replace")
    m = re.search(r'#define\s+BEMFA_UID\s+"([0-9a-fA-F]+)"', text)
    if not m:
        sys.exit("BEMFA_UID not found in src/secrets.h")
    return m.group(1)


def create(uid: str, topic: str, ttype: int, name: str) -> str:
    body = json.dumps({"uid": uid, "topic": topic, "type": ttype, "name": name},
                      ensure_ascii=False).encode("utf-8")
    req = urllib.request.Request(API, data=body, headers={"Content-Type": "application/json"})
    ctx = ssl.create_default_context()
    try:
        with urllib.request.urlopen(req, timeout=20, context=ctx) as r:
            raw = r.read().decode("utf-8", "replace")
    except Exception as exc:  # network error: report, keep going
        return f"error: {exc}"
    try:
        j = json.loads(raw)
    except json.JSONDecodeError:
        return raw[:120]
    code = j.get("code")
    if code == 0:
        return "ok"
    return f"code={code} {j.get('message') or j.get('msg') or ''}"


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--list", action="store_true")
    args = ap.parse_args()

    uid = uid_from_secrets()
    print(f"uid={uid[:6]}…{uid[-4:]}  {len(TOPICS)} topics")
    if args.list:
        for t, ty, n in TOPICS:
            print(f"  {t:<16} type={ty}  {n}")
        return 0

    bad = 0
    for t, ty, n in TOPICS:
        r = create(uid, t, ty, n)
        print(f"  {t:<16} {n:<8} -> {r}")
        if r not in ("ok",):
            # 40006/已存在 is the normal answer on a re-run; anything else is worth seeing
            if "exist" not in r.lower() and "已存在" not in r and "40006" not in r:
                bad += 1
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
