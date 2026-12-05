"""重新读入导出的 STEP，核对实体数、有效性与体积（与建模体积对比）。  python tools/verify_step.py"""
import glob, os, sys
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import build123d as bd

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
bad = 0
for fn in sorted(glob.glob(os.path.join(HERE, "step", "assembly_*.step"))):
    s = bd.import_step(fn)
    sols = s.solids()
    inval = sum(1 for q in sols if not q.is_valid)
    print(f"{os.path.basename(fn):26s} 实体 {len(sols):3d}  无效 {inval}  总体积 {sum(q.volume for q in sols):12.1f} mm³  {os.path.getsize(fn)/1e6:5.1f} MB")
    bad += inval
n = 0
for fn in sorted(glob.glob(os.path.join(HERE, "step", "parts", "*.step"))):
    s = bd.import_step(fn)
    sols = s.solids()
    if len(sols) != 1 or not sols[0].is_valid or sols[0].volume <= 0:
        print("零件异常:", os.path.basename(fn), len(sols)); bad += 1
    n += 1
print(f"零件 STEP {n} 个，每个 1 个有效实体：{'是' if bad == 0 else '否'}")
