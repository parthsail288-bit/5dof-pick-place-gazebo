import os
import struct

mdir = os.path.expanduser("~/sw_arm_ws/src/sw_arm_description/meshes")

def load_pts(name):
    out = []
    with open(os.path.join(mdir, name), "rb") as f:
        f.read(80)
        num_tri = struct.unpack("<I", f.read(4))[0]
        for _ in range(num_tri):
            d = struct.unpack("<12fH", f.read(50))
            out.append((d[3], d[4], d[5]))
            out.append((d[6], d[7], d[8]))
            out.append((d[9], d[10], d[11]))
    return out

pairs = [
    ("rotating_base.stl", "arm_1.stl"),
    ("arm_1.stl", "arm_02.stl"),
    ("arm_02.stl", "arm_3.stl"),
    ("arm_3.stl", "gripper_base.stl"),
    ("gripper_base.stl", "gear_arm_1.stl"),
    ("gripper_base.stl", "gear_arm_2.stl"),
    ("gripper_base.stl", "link_1.stl"),
    ("gripper_base.stl", "link_2.stl"),
    ("gripper_base.stl", "link_3.stl"),
    ("gripper_base.stl", "link_4.stl"),
    ("gear_arm_1.stl", "left_grip.stl"),
    ("gear_arm_2.stl", "right_grip.stl")
]

for a, b in pairs:
    pa, pb = load_pts(a), load_pts(b)
    ba = [(min(p[i] for p in pa), max(p[i] for p in pa)) for i in range(3)]
    bb = [(min(p[i] for p in pb), max(p[i] for p in pb)) for i in range(3)]
    ov = [(max(ba[i][0], bb[i][0]) - 2.0, min(ba[i][1], bb[i][1]) + 2.0) for i in range(3)]
    ia = [p for p in pa if all(ov[i][0] <= p[i] <= ov[i][1] for i in range(3))]
    ib = [p for p in pb if all(ov[i][0] <= p[i] <= ov[i][1] for i in range(3))]
    print(f"=== {a} <-> {b} ===")
    for nm, ip in [(a, ia), (b, ib)]:
        if ip:
            mn = [min(p[i] for p in ip) for i in range(3)]
            mx = [max(p[i] for p in ip) for i in range(3)]
            md = [(mn[i] + mx[i]) / 2.0 for i in range(3)]
            print(f"  {nm:18s} Min({mn[0]:6.2f},{mn[1]:6.2f},{mn[2]:6.2f}) Max({mx[0]:6.2f},{mx[1]:6.2f},{mx[2]:6.2f}) Mid({md[0]:6.2f},{md[1]:6.2f},{md[2]:6.2f})")
