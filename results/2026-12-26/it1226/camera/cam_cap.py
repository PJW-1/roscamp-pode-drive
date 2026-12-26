#!/usr/bin/env python3
# 로봇에서 돈다: 원래 카메라 튜닝 파일에서 노출 10 ms, 감도 3.5배까지로 막은 사본을 /tmp에 만든다(원본은 그대로)
import json
src, dst = "/usr/local/share/libcamera/ipa/rpi/vc4/ov5647.json", "/tmp/ov5647_cap_1226.json"
d = json.load(open(src)); n = 0
for a in d["algorithms"]:
    if "rpi.agc" in a:
        c = a["rpi.agc"]
        for ch in c.get("channels", [c]):
            for m in ch["exposure_modes"].values():
                m["shutter"], m["gain"] = [100, 5000, 10000], [1.0, 2.0, 3.5]; n += 1
assert n, "rpi.agc 없음"
json.dump(d, open(dst, "w"), indent=1); print(dst, "노출 방식", n)
