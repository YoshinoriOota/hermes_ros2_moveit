#!/usr/bin/env python3
import json, sys, urllib.parse, urllib.request

text_path, out_path = sys.argv[1], sys.argv[2]
speaker = sys.argv[3] if len(sys.argv) > 3 and sys.argv[3] else "3"
base = "http://127.0.0.1:50021"
SPEED = 1.1     # 話す速さ(1.0 が標準)

text = open(text_path, encoding="utf-8").read()
q = urllib.parse.urlencode({"text": text, "speaker": speaker})
query = json.loads(urllib.request.urlopen(
    urllib.request.Request(f"{base}/audio_query?{q}", method="POST")).read())
query["speedScale"] = SPEED

req = urllib.request.Request(f"{base}/synthesis?speaker={speaker}",
                            data=json.dumps(query).encode("utf-8"),
                            method="POST", headers={"Content-Type": "application/json"})
open(out_path, "wb").write(urllib.request.urlopen(req).read())
