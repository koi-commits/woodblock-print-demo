"""导出每个零件的 GLB（设计姿态，带材质颜色）+ 网页用清单与内嵌数据。

  python export_glb.py
输出：
  glb/<part>.glb                    每个零件一个 GLB（单位 m、glTF Y-up，build123d 标准导出）
  viewer/data/parts.js              零件清单（组别、材质、中文名、爆炸偏移、是否参与剖切）
  viewer/data/glb_data.js           上述 GLB 的 base64 内嵌副本（使 file:// 双击也能加载）
"""
import base64, json, os
import build123d as bd
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
from OCP.TopLoc import TopLoc_Location
import params as P
import parts as PT
from assembly import MAT_COLOR, HERE

DEFL = {"default": (0.04, 0.25), "big": (0.15, 0.3), "coil": (0.06, 0.7), "knurl": (0.05, 0.45)}
COIL = {"main_spring", "close_spring", "torsion_spring"}
KNURL = {"dial_nut", "knob_X", "knob_Y", "knob_T", "thumb_cap_1", "thumb_cap_2"}
BIG = {"base_plate", "datum_platform", "block_base", "shim", "woodblock", "clamp_strip"}


def baked(shape):
    """把形状的 Location 烘焙进几何（复制变换）。build123d 0.13 的 glTF 导出对带 Location 的形状
    会把 Z-up 平移量直接写进 Y-up 节点（平移未随根节点 −90° 旋转），导致零件错位；烘焙后 Location 为单位阵即可规避。"""
    w = shape.wrapped
    tr = w.Location().Transformation()
    out = BRepBuilderAPI_Transform(w.Located(TopLoc_Location()), tr, True).Shape()
    return bd.Compound(out) if isinstance(shape, bd.Compound) else bd.Solid(out)


def main():
    parts = PT.build_parts()
    gd = os.path.join(HERE, "glb")
    vd = os.path.join(HERE, "viewer", "data")
    os.makedirs(gd, exist_ok=True)
    os.makedirs(vd, exist_ok=True)
    manifest, blobs = [], {}
    for p in parts:
        s = baked(p.solid)
        s.color = bd.Color(*MAT_COLOR[p.mat])
        s.label = p.name
        kind = "big" if p.name in BIG else "coil" if p.name in COIL else "knurl" if p.name in KNURL else "default"
        lin, ang = DEFL[kind]
        fn = os.path.join(gd, f"{p.name}.glb")
        bd.export_gltf(s, fn, binary=True, linear_deflection=lin, angular_deflection=ang)
        data = open(fn, "rb").read()
        blobs[p.name] = base64.b64encode(data).decode()
        bb = p.solid.bounding_box()
        manifest.append(dict(name=p.name, group=p.group, mat=p.mat, cat=p.cat, label=p.label, spec=p.spec,
                             explode=[float(v) for v in p.explode], section=p.section,
                             center=[bb.center().X, bb.center().Y, bb.center().Z],
                             bbox=[bb.min.X, bb.min.Y, bb.min.Z, bb.max.X, bb.max.Y, bb.max.Z], bytes=len(data)))
        print(f"{p.name:22s} {len(data)/1024:8.1f} KB")
    with open(os.path.join(vd, "parts.js"), "w", encoding="utf-8") as f:
        f.write("window.PARTS=" + json.dumps(manifest, ensure_ascii=False) + ";\n")
    with open(os.path.join(vd, "glb_data.js"), "w", encoding="utf-8") as f:
        f.write("window.GLB_DATA=" + json.dumps(blobs) + ";\n")
    tot = sum(m["bytes"] for m in manifest)
    print(f"total GLB {tot/1e6:.2f} MB, parts {len(manifest)}")


if __name__ == "__main__":
    main()
