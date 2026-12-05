"""核对每个 GLB（glTF Y-up、米）换算回 Z-up 毫米后的包围盒与建模包围盒一致。  python3 tools/verify_glb.py"""
import json, os, struct
import numpy as np

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
src = open(os.path.join(HERE, "viewer", "data", "parts.js"), encoding="utf-8").read()
man = json.loads(src[src.index("["):src.rindex("]") + 1])


def q2m(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


res = []
for m in man:
    b = open(os.path.join(HERE, "glb", m["name"] + ".glb"), "rb").read()
    n = struct.unpack("<I", b[12:16])[0]
    j = json.loads(b[20:20 + n])
    nd = j["nodes"][0]
    R, t = q2m(nd.get("rotation", [0, 0, 0, 1])), np.array(nd.get("translation", [0, 0, 0]))
    acc = [a for a in j["accessors"] if "min" in a and len(a["min"]) == 3]
    mn, mx = np.min([a["min"] for a in acc], 0), np.max([a["max"] for a in acc], 0)
    c = np.array([[x, y, z] for x in (mn[0], mx[0]) for y in (mn[1], mx[1]) for z in (mn[2], mx[2])]) @ R.T + t
    zup = np.stack([c[:, 0], -c[:, 2], c[:, 1]], 1) * 1000
    err = max(np.abs(zup.min(0) - m["bbox"][:3]).max(), np.abs(zup.max(0) - m["bbox"][3:]).max())
    res.append((err, m["name"]))
res.sort(reverse=True)
print(f"GLB {len(res)} 个；包围盒最大偏差 {res[0][0]:.3f} mm（{res[0][1]}）；>0.1 mm 的：{[n for e, n in res if e > 0.1] or '无'}")
