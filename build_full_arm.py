import os
import struct
import math
import re

mdir = os.path.expanduser("~/sw_arm_ws/src/sw_arm_description/meshes")
urdf_out = os.path.expanduser("~/sw_arm_ws/src/sw_arm_description/urdf/sw_arm.urdf.xacro")
moveit_cfg_dir = os.path.expanduser("~/sw_arm_ws/src/sw_arm_moveit_config/config")

def load_tris(name):
    tris = []
    with open(os.path.join(mdir, name), "rb") as f:
        f.read(80)
        num_tri = struct.unpack("<I", f.read(4))[0]
        for _ in range(num_tri):
            d = struct.unpack("<12fH", f.read(50))
            n = (d[0], d[1], d[2])
            v1 = (d[3], d[4], d[5])
            v2 = (d[6], d[7], d[8])
            v3 = (d[9], d[10], d[11])
            tris.append((n, (v1, v2, v3)))
    return tris

structural = [
    "base_plate.stl", "rotating_base.stl", "arm_1.stl", "arm_02.stl",
    "arm_3.stl", "gripper_base.stl", "gear_arm_1.stl", "gear_arm_2.stl",
    "link_1.stl", "link_2.stl", "link_3.stl", "link_4.stl",
    "left_grip.stl", "right_grip.stl"
]

meshes = {}
servo_files = []

for fname in sorted(os.listdir(mdir)):
    if fname in structural:
        meshes[fname] = load_tris(fname)
    elif (fname.endswith(".stl") or fname.endswith(".STL")) and ("servo" in fname.lower()) and ("horn" not in fname.lower()):
        meshes[fname] = load_tris(fname)
        servo_files.append(fname)

def sw_to_urdf_pt(pt_mm):
    return (pt_mm[0] * 0.001, -pt_mm[2] * 0.001, pt_mm[1] * 0.001)

def sw_to_urdf_vec(vec):
    ux, uy, uz = vec[0], -vec[2], vec[1]
    mag = math.sqrt(ux*ux + uy*uy + uz*uz)
    if mag < 1e-9: return (0.0, 0.0, 1.0)
    return (ux/mag, uy/mag, uz/mag)

def get_bbox(stl_name):
    pts = [v for _, vs in meshes[stl_name] for v in vs]
    mn = [min(p[i] for p in pts) for i in range(3)]
    mx = [max(p[i] for p in pts) for i in range(3)]
    mid = [(mn[i] + mx[i]) / 2.0 for i in range(3)]
    return mn, mx, mid

def find_joint_pivot_and_axis(parent_stl, child_stl, pad=2.5):
    t1, t2 = meshes[parent_stl], meshes[child_stl]
    pts1 = [v for _, vs in t1 for v in vs]
    pts2 = [v for _, vs in t2 for v in vs]
    b1 = [(min(p[i] for p in pts1), max(p[i] for p in pts1)) for i in range(3)]
    b2 = [(min(p[i] for p in pts2), max(p[i] for p in pts2)) for i in range(3)]
    ov = [(max(b1[i][0], b2[i][0]) - pad, min(b1[i][1], b2[i][1]) + pad) for i in range(3)]
    in1 = [p for p in pts1 if all(ov[i][0] <= p[i] <= ov[i][1] for i in range(3))]
    in2 = [p for p in pts2 if all(ov[i][0] <= p[i] <= ov[i][1] for i in range(3))]
    all_in = in1 + in2
    if not all_in: return find_joint_pivot_and_axis(parent_stl, child_stl, pad=pad*2.0)
    mn = [min(p[i] for p in all_in) for i in range(3)]
    mx = [max(p[i] for p in all_in) for i in range(3)]
    pivot_sw = ((mn[0]+mx[0])/2.0, (mn[1]+mx[1])/2.0, (mn[2]+mx[2])/2.0)

    face_normals = []
    for tris in (t1, t2):
        for n, vs in tris:
            if all(all(ov[i][0] <= v[i] <= ov[i][1] for i in range(3)) for v in vs):
                ax, ay, az = vs[1][0]-vs[0][0], vs[1][1]-vs[0][1], vs[1][2]-vs[0][2]
                bx, by, bz = vs[2][0]-vs[0][0], vs[2][1]-vs[0][1], vs[2][2]-vs[0][2]
                cx, cy, cz = ay*bz - az*by, az*bx - ax*bz, ax*by - ay*bx
                area = 0.5 * math.sqrt(cx*cx + cy*cy + cz*cz)
                if area > 1.5:
                    nx, ny, nz = n
                    if (nx < -0.01) or (abs(nx) <= 0.01 and ny < -0.01) or (abs(nx) <= 0.01 and abs(ny) <= 0.01 and nz < 0):
                        nx, ny, nz = -nx, -ny, -nz
                    face_normals.append((nx, ny, nz, area))
    best_axis = (1.0, 0.0, 0.0)
    best_score = -1.0
    for nx, ny, nz, _ in face_normals:
        score = sum(a for x, y, z, a in face_normals if abs(nx*x + ny*y + nz*z) > 0.98)
        if score > best_score:
            best_score = score
            best_axis = (nx, ny, nz)
    return pivot_sw, best_axis

p_base_sw = (70.945, 28.15, 80.225)
p_shld_sw = (70.945, 78.15, 80.225)
p_ua_sw, ax_ua_sw = find_joint_pivot_and_axis("rotating_base.stl", "arm_1.stl")
p_fa_sw, ax_fa_sw = find_joint_pivot_and_axis("arm_1.stl", "arm_02.stl")
p_wr_sw, ax_wr_sw = find_joint_pivot_and_axis("arm_02.stl", "arm_3.stl")
p_gb_sw, ax_gb_sw = find_joint_pivot_and_axis("arm_3.stl", "gripper_base.stl")
p_ga1_sw, ax_ga1_sw = find_joint_pivot_and_axis("gripper_base.stl", "gear_arm_1.stl")
p_ga2_sw, ax_ga2_sw = find_joint_pivot_and_axis("gripper_base.stl", "gear_arm_2.stl")
p_l1_sw,  ax_l1_sw  = find_joint_pivot_and_axis("gripper_base.stl", "link_1.stl")
p_l2_sw,  ax_l2_sw  = find_joint_pivot_and_axis("gripper_base.stl", "link_2.stl")
p_l3_sw,  ax_l3_sw  = find_joint_pivot_and_axis("gripper_base.stl", "link_3.stl")
p_l4_sw,  ax_l4_sw  = find_joint_pivot_and_axis("gripper_base.stl", "link_4.stl")
p_lg_sw,  ax_lg_sw  = find_joint_pivot_and_axis("gear_arm_1.stl", "left_grip.stl")
p_rg_sw,  ax_rg_sw  = find_joint_pivot_and_axis("gear_arm_2.stl", "right_grip.stl")

housing_candidates = [
    ("base_link", "base_plate.stl", p_base_sw),
    ("shoulder_link", "rotating_base.stl", p_shld_sw),
    ("upper_arm_link", "arm_1.stl", p_ua_sw),
    ("forearm_link", "arm_02.stl", p_fa_sw),
    ("wrist_link", "arm_3.stl", p_wr_sw),
    ("gripper_base_link", "gripper_base.stl", p_gb_sw),
]

servo_xml_blocks = []
for idx, sfile in enumerate(servo_files):
    smn, smx, smid = get_bbox(sfile)
    best_link, best_piv, best_dist = None, None, 999999.0
    for lname, hstl, lpiv in housing_candidates:
        hmn, hmx, hmid = get_bbox(hstl)
        dist = math.sqrt(sum((smid[i] - hmid[i])**2 for i in range(3)))
        if dist < best_dist:
            best_dist, best_link, best_piv = dist, lname, lpiv

    s_scale = 0.001008
    up = sw_to_urdf_pt(best_piv)
    us = sw_to_urdf_pt(smid)
    dx, dy, dz = us[0] - up[0], us[1] - up[1], us[2] - up[2]
    ox, oy, oz = -smid[0] * s_scale, smid[2] * s_scale, -smid[1] * s_scale

    s_link_name = f"servo_{idx+1}_link"
    s_joint_name = f"servo_{idx+1}_fixed_joint"
    servo_xml_blocks.append(f"""
  <link name="{s_link_name}">
    <visual>
      <origin xyz="{ox:.6f} {oy:.6f} {oz:.6f}" rpy="1.5707963 0 0"/>
      <geometry><mesh filename="package://sw_arm_description/meshes/{sfile}" scale="{s_scale:.6f} {s_scale:.6f} {s_scale:.6f}"/></geometry>
      <material name="pitch_black"/>
    </visual>
    <collision>
      <origin xyz="{ox:.6f} {oy:.6f} {oz:.6f}" rpy="1.5707963 0 0"/>
      <geometry><mesh filename="package://sw_arm_description/meshes/{sfile}" scale="{s_scale:.6f} {s_scale:.6f} {s_scale:.6f}"/></geometry>
    </collision>
  </link>
  <joint name="{s_joint_name}" type="fixed">
    <parent link="{best_link}"/>
    <child link="{s_link_name}"/>
    <origin xyz="{dx:.6f} {dy:.6f} {dz:.6f}" rpy="0 0 0"/>
  </joint>""")

def make_link_xml(link_name, stl_name, pivot_sw, color):
    u = sw_to_urdf_pt(pivot_sw)
    return f"""
  <link name="{link_name}">
    <visual>
      <origin xyz="{-u[0]:.6f} {-u[1]:.6f} {-u[2]:.6f}" rpy="1.5707963 0 0"/>
      <geometry><mesh filename="package://sw_arm_description/meshes/{stl_name}" scale="0.001 0.001 0.001"/></geometry>
      <material name="{color}"/>
    </visual>
    <collision>
      <origin xyz="{-u[0]:.6f} {-u[1]:.6f} {-u[2]:.6f}" rpy="1.5707963 0 0"/>
      <geometry><mesh filename="package://sw_arm_description/meshes/{stl_name}" scale="0.001 0.001 0.001"/></geometry>
    </collision>
  </link>"""

def make_joint_xml(joint_name, jtype, parent_link, child_link, parent_piv_sw, child_piv_sw, axis_sw, lower=-3.14159, upper=3.14159, mimic=None, multiplier=1.0):
    up = sw_to_urdf_pt(parent_piv_sw)
    uc = sw_to_urdf_pt(child_piv_sw)
    dx, dy, dz = uc[0] - up[0], uc[1] - up[1], uc[2] - up[2]
    ax = sw_to_urdf_vec(axis_sw)
    mimic_xml = f'\n    <mimic joint="{mimic}" multiplier="{multiplier}" offset="0.0"/>' if mimic else ""
    limit_xml = f'\n    <limit lower="{lower:.3f}" upper="{upper:.3f}" effort="10.0" velocity="2.0"/>' if jtype == "revolute" else ""
    return f"""
  <joint name="{joint_name}" type="{jtype}">
    <parent link="{parent_link}"/>
    <child link="{child_link}"/>
    <origin xyz="{dx:.6f} {dy:.6f} {dz:.6f}" rpy="0 0 0"/>
    <axis xyz="{ax[0]:.6f} {ax[1]:.6f} {ax[2]:.6f}"/>{limit_xml}{mimic_xml}
  </joint>"""

ros2_control_block = """
  <ros2_control name="FakeSystem" type="system">
    <hardware><plugin>mock_components/GenericSystem</plugin></hardware>
    <joint name="base_rotation_joint">
      <command_interface name="position"/>
      <state_interface name="position"><param name="initial_value">0.0</param></state_interface>
      <state_interface name="velocity"/>
    </joint>
    <joint name="shoulder_joint">
      <command_interface name="position"/>
      <state_interface name="position"><param name="initial_value">0.0</param></state_interface>
      <state_interface name="velocity"/>
    </joint>
    <joint name="elbow_joint">
      <command_interface name="position"/>
      <state_interface name="position"><param name="initial_value">0.0</param></state_interface>
      <state_interface name="velocity"/>
    </joint>
    <joint name="wrist_pitch_joint">
      <command_interface name="position"/>
      <state_interface name="position"><param name="initial_value">0.0</param></state_interface>
      <state_interface name="velocity"/>
    </joint>
    <joint name="wrist_joint">
      <command_interface name="position"/>
      <state_interface name="position"><param name="initial_value">0.0</param></state_interface>
      <state_interface name="velocity"/>
    </joint>
    <joint name="gripper">
      <command_interface name="position"/>
      <state_interface name="position"><param name="initial_value">0.0</param></state_interface>
      <state_interface name="velocity"/>
    </joint>
  </ros2_control>
"""

urdf_content = f"""<?xml version="1.0"?>
<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="sw_robot_arm">

  <material name="white"><color rgba="0.95 0.95 0.95 1.0"/></material>
  <material name="blue"><color rgba="0.10 0.45 0.90 1.0"/></material>
  <material name="pitch_black"><color rgba="0.08 0.08 0.08 1.0"/></material>

{make_link_xml("base_link", "base_plate.stl", p_base_sw, "white")}
{make_joint_xml("base_rotation_joint", "revolute", "base_link", "shoulder_link", p_base_sw, p_shld_sw, (0, 1, 0), -3.142, 3.142)}

{make_link_xml("shoulder_link", "rotating_base.stl", p_shld_sw, "blue")}
{make_joint_xml("shoulder_joint", "revolute", "shoulder_link", "upper_arm_link", p_shld_sw, p_ua_sw, ax_ua_sw, -1.873, 0.696)}

{make_link_xml("upper_arm_link", "arm_1.stl", p_ua_sw, "blue")}
{make_joint_xml("elbow_joint", "revolute", "upper_arm_link", "forearm_link", p_ua_sw, p_fa_sw, ax_fa_sw, -3.142, 0.391)}

{make_link_xml("forearm_link", "arm_02.stl", p_fa_sw, "blue")}
{make_joint_xml("wrist_pitch_joint", "revolute", "forearm_link", "wrist_link", p_fa_sw, p_wr_sw, ax_wr_sw, -1.817, 1.919)}

{make_link_xml("wrist_link", "arm_3.stl", p_wr_sw, "blue")}
{make_joint_xml("wrist_joint", "revolute", "wrist_link", "gripper_base_link", p_wr_sw, p_gb_sw, ax_gb_sw, -1.817, 1.919)}

{make_link_xml("gripper_base_link", "gripper_base.stl", p_gb_sw, "white")}
{make_joint_xml("gripper", "revolute", "gripper_base_link", "gear_arm_1_link", p_gb_sw, p_ga1_sw, ax_ga1_sw, -0.654, 1.000)}
{make_link_xml("gear_arm_1_link", "gear_arm_1.stl", p_ga1_sw, "white")}

{make_joint_xml("gear_arm_2_joint", "revolute", "gripper_base_link", "gear_arm_2_link", p_gb_sw, p_ga2_sw, ax_ga2_sw, -1.000, 0.654, mimic="gripper", multiplier=-1.0)}
{make_link_xml("gear_arm_2_link", "gear_arm_2.stl", p_ga2_sw, "white")}

{make_joint_xml("link_1_joint", "revolute", "gripper_base_link", "link_1_link", p_gb_sw, p_l1_sw, ax_ga1_sw, -0.654, 1.000, mimic="gripper", multiplier=1.0)}
{make_link_xml("link_1_link", "link_1.stl", p_l1_sw, "white")}

{make_joint_xml("link_2_joint", "revolute", "gripper_base_link", "link_2_link", p_gb_sw, p_l2_sw, ax_ga1_sw, -0.654, 1.000, mimic="gripper", multiplier=1.0)}
{make_link_xml("link_2_link", "link_2.stl", p_l2_sw, "white")}

{make_joint_xml("link_3_joint", "revolute", "gripper_base_link", "link_3_link", p_gb_sw, p_l3_sw, ax_ga2_sw, -1.000, 0.654, mimic="gripper", multiplier=-1.0)}
{make_link_xml("link_3_link", "link_3.stl", p_l3_sw, "white")}

{make_joint_xml("link_4_joint", "revolute", "gripper_base_link", "link_4_link", p_gb_sw, p_l4_sw, ax_ga2_sw, -1.000, 0.654, mimic="gripper", multiplier=-1.0)}
{make_link_xml("link_4_link", "link_4.stl", p_l4_sw, "white")}

{make_joint_xml("left_grip_tip_joint", "revolute", "gear_arm_1_link", "left_finger_link", p_ga1_sw, p_lg_sw, ax_ga1_sw, -1.000, 0.654, mimic="gripper", multiplier=-1.0)}
{make_link_xml("left_finger_link", "left_grip.stl", p_lg_sw, "blue")}

{make_joint_xml("right_grip_tip_joint", "revolute", "gear_arm_2_link", "right_finger_link", p_ga2_sw, p_rg_sw, ax_ga2_sw, -0.654, 1.000, mimic="gripper", multiplier=1.0)}
{make_link_xml("right_finger_link", "right_grip.stl", p_rg_sw, "blue")}

{"".join(servo_xml_blocks)}

{ros2_control_block}
</robot>
"""

with open(urdf_out, "w") as f:
    f.write(urdf_content)
print("1. Wrote URDF with collision geometry and ros2_control tag to:", urdf_out)

if os.path.isdir(moveit_cfg_dir):
    jl_path = os.path.join(moveit_cfg_dir, "joint_limits.yaml")
    if os.path.exists(jl_path):
        with open(jl_path, "r") as f: lines = f.readlines()
        new_lines = [re.sub(r"(max_velocity:\s*)(\d+)(\s*)$", r"\g<1>\g<2>.0\g<3>", re.sub(r"(max_acceleration:\s*)(\d+)(\s*)$", r"\g<1>\g<2>.0\g<3>", line)) for line in lines]
        with open(jl_path, "w") as f: f.writelines(new_lines)
        print("2. Patched joint_limits.yaml (converted integer limits to float .0)")

    mx_path = os.path.join(moveit_cfg_dir, "sw_robot_arm.urdf.xacro")
    if os.path.exists(mx_path):
        with open(mx_path, "w") as f:
            f.write('<?xml version="1.0"?>\n<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="sw_robot_arm">\n    <xacro:include filename="$(find sw_arm_description)/urdf/sw_arm.urdf.xacro" />\n</robot>\n')
        print("3. Simplified MoveIt wrapper sw_robot_arm.urdf.xacro")

    srdf_path = os.path.join(moveit_cfg_dir, "sw_robot_arm.srdf")
    if os.path.exists(srdf_path):
        with open(srdf_path, "r") as f: srdf = f.read()
        all_links = ["base_link", "shoulder_link", "upper_arm_link", "forearm_link", "wrist_link", "gripper_base_link", "gear_arm_1_link", "gear_arm_2_link", "link_1_link", "link_2_link", "link_3_link", "link_4_link", "left_finger_link", "right_finger_link"] + [f"servo_{i+1}_link" for i in range(len(servo_files))]
        pairs = [("base_link", "shoulder_link"), ("shoulder_link", "upper_arm_link"), ("upper_arm_link", "forearm_link"), ("forearm_link", "wrist_link"), ("wrist_link", "gripper_base_link")]
        gripper_parts = ["wrist_link", "gripper_base_link", "gear_arm_1_link", "gear_arm_2_link", "link_1_link", "link_2_link", "link_3_link", "link_4_link", "left_finger_link", "right_finger_link"]
        for i in range(len(gripper_parts)):
            for j in range(i+1, len(gripper_parts)): pairs.append((gripper_parts[i], gripper_parts[j]))
        for s_link in [f"servo_{i+1}_link" for i in range(len(servo_files))]:
            for l_name in all_links:
                if s_link != l_name: pairs.append((s_link, l_name))
        disable_xml = "\n".join(f'    <disable_collisions link1="{a}" link2="{b}" reason="Adjacent"/>' for a, b in sorted(set(pairs)))
        if "<disable_collisions" not in srdf:
            srdf = srdf.replace("</robot>", disable_xml + "\n</robot>")
            with open(srdf_path, "w") as f: f.write(srdf)
            print("4. Added collision matrix entries to sw_robot_arm.srdf")

    rviz_path = os.path.join(moveit_cfg_dir, "moveit.rviz")
    if os.path.exists(rviz_path):
        with open(rviz_path, "r") as f: rtxt = f.read()
        rtxt = re.sub(r"Distance:\s*[\d\.]+", "Distance: 0.65", rtxt)
        rtxt = re.sub(r"Cell Size:\s*[\d\.]+", "Cell Size: 0.1", rtxt)
        with open(rviz_path, "w") as f: f.write(rtxt)
        print("5. Updated MoveIt RViz camera distance")
