#!/usr/bin/env python3
import os
import glob
import math
import struct

ws = os.path.expanduser("~/sw_arm_ws")
mdir = os.path.join(ws, "src/sw_arm_description/meshes")
os.makedirs(mdir, exist_ok=True)

worlds_paths = [
    os.path.join(ws, "src/sw_arm_moveit_config/worlds/pick_place_world.sdf"),
    os.path.join(ws, "install/sw_arm_moveit_config/share/sw_arm_moveit_config/worlds/pick_place_world.sdf"),
]
install_mdir = os.path.join(ws, "install/sw_arm_description/share/sw_arm_description/meshes")
os.makedirs(install_mdir, exist_ok=True)

# -------------------------------------------------------------------------
# 0. Inject DetachableJoint Plugin for green_box into Active URDF/Xacro
# -------------------------------------------------------------------------
plugin_block = """
  <!-- GAZEBO_GRASP_PLUGIN_START -->
  <gazebo>
    <plugin filename="gz-sim-detachable-joint-system" name="gz::sim::systems::DetachableJoint">
      <parent_link>gripper_base_link</parent_link>
      <child_model>green_box</child_model>
      <child_link>box_link</child_link>
      <detach_topic>/gripper/detach_object</detach_topic>
      <attach_topic>/gripper/attach_object</attach_topic>
      <output_topic>/gripper/object_state</output_topic>
      <suppress_child_warning>true</suppress_child_warning>
    </plugin>
  </gazebo>
  <!-- GAZEBO_GRASP_PLUGIN_END -->
"""

for sub in ("src", "install"):
    base_dir = os.path.join(ws, sub)
    for u in glob.glob(os.path.join(base_dir, "**", "*.urdf*"), recursive=True):
        if "backup" in u:
            continue
        with open(u, "r") as f:
            txt = f.read()
        if "gripper_base_link" in txt and "</robot>" in txt:
            if "DetachableJoint" not in txt:
                txt = txt.replace("</robot>", plugin_block + "\n</robot>")
                with open(u, "w") as f:
                    f.write(txt)
                print(f"0. Added DetachableJoint (green_box) to: {u}")
            elif "<child_model>target_object</child_model>" in txt or "<child_model>red_ball</child_model>" in txt:
                txt = txt.replace("<child_model>target_object</child_model>", "<child_model>green_box</child_model>")
                txt = txt.replace("<child_link>object_link</child_link>", "<child_link>box_link</child_link>")
                txt = txt.replace("<child_model>red_ball</child_model>", "<child_model>green_box</child_model>")
                txt = txt.replace("<child_link>ball_link</child_link>", "<child_link>box_link</child_link>")
                with open(u, "w") as f:
                    f.write(txt)
                print(f"0. Updated DetachableJoint target to green_box in: {u}")

# -------------------------------------------------------------------------
# 1. Calibrated Green Box & Opposite-Side Brown Basket Poses
# -------------------------------------------------------------------------
green_box_pose = "0.0210 -0.2103 0.7890 0 0 0.0815"
brown_basket_pose = "0.1850 -0.1750 0.7700 0 0 0"

print(f"1. Locked Pick-and-Place poses:\n   Green Box:    [{green_box_pose}]\n   Brown Basket: [{brown_basket_pose}]")


# -------------------------------------------------------------------------
# 2. Procedural High-Resolution Binary STL Mesh Generator
# -------------------------------------------------------------------------
def write_stl(filename, triangles):
    for target_dir in (mdir, install_mdir):
        if os.path.exists(target_dir):
            path = os.path.join(target_dir, filename)
            with open(path, "wb") as f:
                f.write(b"\x00" * 80)
                f.write(struct.pack("<I", len(triangles)))
                for v1, v2, v3 in triangles:
                    ax, ay, az = v2[0] - v1[0], v2[1] - v1[1], v2[2] - v1[2]
                    bx, by, bz = v3[0] - v1[0], v3[1] - v1[1], v3[2] - v1[2]
                    nx, ny, nz = ay * bz - az * by, az * bx - ax * bz, ax * by - ay * bx
                    mag = math.sqrt(nx * nx + ny * ny + nz * nz) or 1.0
                    f.write(struct.pack("<12fH", nx / mag, ny / mag, nz / mag, *v1, *v2, *v3, 0))


def make_superellipsoid(cx, cy, cz, rx, ry, rz, e1=0.35, e2=0.35, nu=20, nv=20, tilt_x=0.0):
    tris = []

    def sgn_pow(val, p):
        return math.copysign(abs(val) ** p, val)

    pts = []
    for i in range(nu + 1):
        u = -math.pi / 2.0 + math.pi * i / nu
        cu, su = math.cos(u), math.sin(u)
        row = []
        for j in range(nv + 1):
            v = -math.pi + 2.0 * math.pi * j / nv
            cv, sv = math.cos(v), math.sin(v)
            x = rx * sgn_pow(cu, e1) * sgn_pow(cv, e2)
            y = ry * sgn_pow(cu, e1) * sgn_pow(sv, e2)
            z = rz * sgn_pow(su, e1)
            if abs(tilt_x) > 1e-5:
                ca, sa = math.cos(tilt_x), math.sin(tilt_x)
                y, z = y * ca - z * sa, y * sa + z * ca
            row.append((cx + x, cy + y, cz + z))
        pts.append(row)

    for i in range(nu):
        for j in range(nv):
            p00, p10 = pts[i][j], pts[i + 1][j]
            p11, p01 = pts[i + 1][j + 1], pts[i][j + 1]
            tris.append((p00, p10, p11))
            tris.append((p00, p11, p01))
    return tris


def make_lathe_surface(profile_rz, cx=0.0, cy=0.0, cz=0.0, n_theta=32):
    tris = []
    rings = []
    for r, z in profile_rz:
        ring = []
        for k in range(n_theta + 1):
            th = 2.0 * math.pi * k / n_theta
            ring.append((cx + r * math.cos(th), cy + r * math.sin(th), cz + z))
        rings.append(ring)
    for i in range(len(rings) - 1):
        for k in range(n_theta):
            p00, p10 = rings[i][k], rings[i + 1][k]
            p11, p01 = rings[i + 1][k + 1], rings[i][k + 1]
            tris.append((p00, p01, p11))
            tris.append((p00, p11, p10))
    return tris


# A. Sculpted 3-Seater Leather Couch
couch_tris = []
couch_tris += make_superellipsoid(0.0, 0.0, 0.16, 0.98, 0.41, 0.09, 0.25, 0.25)
for sx in (-0.60, 0.0, 0.60):
    couch_tris += make_superellipsoid(sx, 0.06, 0.32, 0.295, 0.34, 0.085, 0.42, 0.42)
for sx in (-0.60, 0.0, 0.60):
    couch_tris += make_superellipsoid(sx, -0.26, 0.58, 0.295, 0.11, 0.24, 0.45, 0.45, tilt_x=0.18)
couch_tris += make_superellipsoid(0.0, -0.36, 0.50, 0.98, 0.07, 0.32, 0.25, 0.25)
for ax in (-0.95, 0.95):
    couch_tris += make_superellipsoid(ax, 0.0, 0.38, 0.095, 0.41, 0.18, 0.35, 0.35)
    couch_tris += make_superellipsoid(ax, 0.02, 0.54, 0.11, 0.40, 0.065, 0.60, 0.45)
write_stl("couch_luxury.stl", couch_tris)

# B. Sculpted Leather Club Armchair
chair_tris = []
chair_tris += make_superellipsoid(0.0, 0.0, 0.16, 0.38, 0.38, 0.09, 0.25, 0.25)
chair_tris += make_superellipsoid(0.0, 0.05, 0.32, 0.28, 0.32, 0.085, 0.42, 0.42)
chair_tris += make_superellipsoid(0.0, -0.24, 0.56, 0.29, 0.11, 0.23, 0.45, 0.45, tilt_x=0.18)
chair_tris += make_superellipsoid(0.0, -0.33, 0.48, 0.38, 0.06, 0.30, 0.25, 0.25)
for ax in (-0.34, 0.34):
    chair_tris += make_superellipsoid(ax, 0.0, 0.38, 0.085, 0.38, 0.17, 0.35, 0.35)
    chair_tris += make_superellipsoid(ax, 0.02, 0.52, 0.095, 0.37, 0.06, 0.60, 0.45)
write_stl("armchair_luxury.stl", chair_tris)

# C. Ceramic Planter Pot & Botanical Leaves
pot_profile = [
    (0.00, 0.00), (0.14, 0.00), (0.16, 0.10), (0.19, 0.25),
    (0.22, 0.38), (0.24, 0.40), (0.24, 0.44), (0.20, 0.44),
    (0.19, 0.39), (0.00, 0.39),
]
write_stl("plant_pot.stl", make_lathe_surface(pot_profile, n_theta=36))

leaves_tris = []
leaves_tris += make_lathe_surface([(0.025, 0.38), (0.020, 0.65), (0.012, 0.95), (0.0, 0.98)], n_theta=16)
golden_angle = 2.39996323
for k in range(18):
    az = k * golden_angle
    z_base = 0.52 + (k / 18.0) * 0.48
    reach = 0.26 - (k / 18.0) * 0.08
    droop = 0.35 - (k / 18.0) * 0.25
    leaf_raw = make_superellipsoid(0.0, reach * 0.55, 0.0, 0.075, reach * 0.52, 0.014, 0.65, 0.65, nu=12, nv=14, tilt_x=droop)
    ca, sa = math.cos(az - math.pi / 2.0), math.sin(az - math.pi / 2.0)
    for v1, v2, v3 in leaf_raw:
        rv = []
        for vx, vy, vz in (v1, v2, v3):
            rx = vx * ca - vy * sa
            ry = vx * sa + vy * ca
            rv.append((rx, ry, vz + z_base))
        leaves_tris.append(tuple(rv))
write_stl("plant_leaves.stl", leaves_tris)

# D. Anatomical Human Meshes
torso_man = make_superellipsoid(0.0, 0.0, 1.07, 0.11, 0.20, 0.27, 0.45, 0.55, nu=18, nv=18)
torso_man += make_superellipsoid(0.02, 0.23, 1.03, 0.048, 0.048, 0.25, 0.45, 0.85, nu=14, nv=14)
torso_man += make_superellipsoid(0.02, -0.23, 1.03, 0.048, 0.048, 0.25, 0.45, 0.85, nu=14, nv=14)
write_stl("man_shirt.stl", torso_man)

trousers_man = make_superellipsoid(0.0, 0.0, 0.80, 0.105, 0.185, 0.07, 0.5, 0.5, nu=14, nv=14)
trousers_man += make_superellipsoid(0.0, 0.095, 0.43, 0.068, 0.068, 0.36, 0.35, 0.85, nu=14, nv=14)
trousers_man += make_superellipsoid(0.0, -0.095, 0.43, 0.068, 0.068, 0.36, 0.35, 0.85, nu=14, nv=14)
write_stl("man_trousers.stl", trousers_man)

torso_woman = make_superellipsoid(0.0, 0.0, 1.01, 0.098, 0.175, 0.24, 0.50, 0.60, nu=18, nv=18)
torso_woman += make_superellipsoid(0.02, 0.205, 0.98, 0.042, 0.042, 0.23, 0.45, 0.85, nu=14, nv=14)
torso_woman += make_superellipsoid(0.02, -0.205, 0.98, 0.042, 0.042, 0.23, 0.45, 0.85, nu=14, nv=14)
write_stl("woman_top.stl", torso_woman)

trousers_woman = make_superellipsoid(0.0, 0.0, 0.76, 0.095, 0.17, 0.07, 0.5, 0.5, nu=14, nv=14)
trousers_woman += make_superellipsoid(0.0, 0.088, 0.41, 0.060, 0.060, 0.34, 0.35, 0.85, nu=14, nv=14)
trousers_woman += make_superellipsoid(0.0, -0.088, 0.41, 0.060, 0.060, 0.34, 0.35, 0.85, nu=14, nv=14)
write_stl("woman_trousers.stl", trousers_woman)

print("2. Generated custom 3D sculpted STL meshes!")

# -------------------------------------------------------------------------
# 3. Floor Tiles & Rug Fringes
# -------------------------------------------------------------------------
tiles_xml = []
idx = 0
for ix in range(-3, 3):
    for iy in range(-3, 3):
        idx += 1
        tx = ix * 0.86 + 0.43
        ty = iy * 0.86 + 0.43 - 0.45
        c = "0.90 0.88 0.84 1" if (ix + iy) % 2 == 0 else "0.85 0.82 0.78 1"
        tiles_xml.append(
            f'        <visual name="tile_{idx}"><pose>{tx:.3f} {ty:.3f} 0.002 0 0 0</pose>'
            f'<geometry><box><size>0.848 0.848 0.004</size></box></geometry>'
            f'<material><ambient>{c}</ambient><diffuse>{c}</diffuse><specular>0.65 0.65 0.65 1</specular>'
            f'<pbr><metal><roughness>0.22</roughness><metalness>0.05</metalness></metal></pbr></material></visual>'
        )
tiles_str = "\n".join(tiles_xml)

fringes_xml = []
for k in range(-9, 10):
    fy = k * 0.045
    fringes_xml.append(
        f'        <visual name="fringe_l_{k+10}"><pose>-1.01 {fy:.3f} 0.002 0 0 0</pose>'
        f'<geometry><box><size>0.06 0.018 0.003</size></box></geometry>'
        f'<material><ambient>0.92 0.88 0.78 1</ambient><diffuse>0.92 0.88 0.78 1</diffuse></material></visual>'
    )
    fringes_xml.append(
        f'        <visual name="fringe_r_{k+10}"><pose>1.01 {fy:.3f} 0.002 0 0 0</pose>'
        f'<geometry><box><size>0.06 0.018 0.003</size></box></geometry>'
        f'<material><ambient>0.92 0.88 0.78 1</ambient><diffuse>0.92 0.88 0.78 1</diffuse></material></visual>'
    )
fringes_str = "\n".join(fringes_xml)

# -------------------------------------------------------------------------
# 4. Write pick_place_world.sdf
# -------------------------------------------------------------------------
house_sdf = f"""<?xml version="1.0" ?>
<sdf version="1.8">
  <world name="pick_place_world">
    <physics name="2ms" type="ignored">
      <max_step_size>0.002</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>

    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>

    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 8 0 0 0</pose>
      <diffuse>0.88 0.86 0.82 1</diffuse>
      <specular>0.45 0.45 0.45 1</specular>
      <direction>-0.25 0.20 -0.90</direction>
    </light>
    <light type="point" name="living_room_warm_lamp">
      <cast_shadows>false</cast_shadows>
      <pose>0.0 -1.10 2.20 0 0 0</pose>
      <diffuse>0.55 0.48 0.38 1</diffuse>
      <specular>0.60 0.55 0.45 1</specular>
      <attenuation>
        <range>8.0</range>
        <constant>0.4</constant>
        <linear>0.08</linear>
        <quadratic>0.02</quadratic>
      </attenuation>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision"><geometry><plane><normal>0 0 1</normal><size>12 12</size></plane></geometry></collision>
        <visual name="grout_base">
          <geometry><plane><normal>0 0 1</normal><size>12 12</size></plane></geometry>
          <material><ambient>0.42 0.40 0.38 1</ambient><diffuse>0.42 0.40 0.38 1</diffuse></material>
        </visual>
{tiles_str}
      </link>
    </model>

    <!-- Workstation Table (Top surface at z = 0.77m) -->
    <model name="work_table">
      <static>true</static>
      <link name="table_link">
        <collision name="top_col">
          <pose>0.0 -0.10 0.75 0 0 0</pose>
          <geometry><box><size>0.90 0.90 0.04</size></box></geometry>
          <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>
        </collision>
        <visual name="top_vis">
          <pose>0.0 -0.10 0.75 0 0 0</pose>
          <geometry><box><size>0.90 0.90 0.04</size></box></geometry>
          <material><ambient>0.82 0.68 0.48 1</ambient><diffuse>0.82 0.68 0.48 1</diffuse></material>
        </visual>
        <visual name="leg1"><pose>0.40 0.30 0.365 0 0 0</pose><geometry><cylinder><radius>0.025</radius><length>0.73</length></cylinder></geometry><material><ambient>0.25 0.25 0.25 1</ambient><diffuse>0.25 0.25 0.25 1</diffuse></material></visual>
        <visual name="leg2"><pose>-0.40 0.30 0.365 0 0 0</pose><geometry><cylinder><radius>0.025</radius><length>0.73</length></cylinder></geometry><material><ambient>0.25 0.25 0.25 1</ambient><diffuse>0.25 0.25 0.25 1</diffuse></material></visual>
        <visual name="leg3"><pose>0.40 -0.50 0.365 0 0 0</pose><geometry><cylinder><radius>0.025</radius><length>0.73</length></cylinder></geometry><material><ambient>0.25 0.25 0.25 1</ambient><diffuse>0.25 0.25 0.25 1</diffuse></material></visual>
        <visual name="leg4"><pose>-0.40 -0.50 0.365 0 0 0</pose><geometry><cylinder><radius>0.025</radius><length>0.73</length></cylinder></geometry><material><ambient>0.25 0.25 0.25 1</ambient><diffuse>0.25 0.25 0.25 1</diffuse></material></visual>
      </link>
    </model>

    <!-- Small Green Box (Tuned Friction & Damping for Clean DetachableJoint Lift) -->
    <model name="green_box">
      <pose>{green_box_pose}</pose>
      <link name="box_link">
        <velocity_decay>
          <linear>0.15</linear>
          <angular>0.20</angular>
        </velocity_decay>
        <inertial>
          <mass>0.040</mass>
          <inertia>
            <ixx>0.000008</ixx><ixy>0</ixy><ixz>0</ixz>
            <iyy>0.000008</iyy><iyz>0</iyz><izz>0.000008</izz>
          </inertia>
        </inertial>
        <collision name="box_collision">
          <geometry><box><size>0.0340 0.0340 0.0400</size></box></geometry>
          <surface>
            <friction><ode><mu>1.5</mu><mu2>1.5</mu2></ode></friction>
            <contact><ode><kp>500000.0</kp><kd>50.0</kd></ode></contact>
          </surface>
        </collision>
        <visual name="box_visual">
          <geometry><box><size>0.0340 0.0340 0.0400</size></box></geometry>
          <material>
            <ambient>0.10 0.80 0.20 1</ambient>
            <diffuse>0.10 0.85 0.20 1</diffuse>
            <specular>0.3 0.3 0.3 1</specular>
          </material>
        </visual>
      </link>
    </model>

    <!-- Hollow Brown Container Box (Placed on Opposite/Right Side of Green Cube) -->
    <model name="brown_basket">
      <static>true</static>
      <pose>{brown_basket_pose}</pose>
      <link name="basket_link">
        <collision name="bot_c"><pose>0 0 0.004 0 0 0</pose><geometry><box><size>0.13 0.13 0.008</size></box></geometry></collision>
        <visual name="bot_v"><pose>0 0 0.004 0 0 0</pose><geometry><box><size>0.13 0.13 0.008</size></box></geometry><material><ambient>0.48 0.29 0.12 1</ambient><diffuse>0.48 0.29 0.12 1</diffuse></material></visual>
        <collision name="w1_c"><pose>0.061 0 0.024 0 0 0</pose><geometry><box><size>0.008 0.13 0.048</size></box></geometry></collision>
        <visual name="w1_v"><pose>0.061 0 0.024 0 0 0</pose><geometry><box><size>0.008 0.13 0.048</size></box></geometry><material><ambient>0.55 0.35 0.16 1</ambient><diffuse>0.55 0.35 0.16 1</diffuse></material></visual>
        <collision name="w2_c"><pose>-0.061 0 0.024 0 0 0</pose><geometry><box><size>0.008 0.13 0.048</size></box></geometry></collision>
        <visual name="w2_v"><pose>-0.061 0 0.024 0 0 0</pose><geometry><box><size>0.008 0.13 0.048</size></box></geometry><material><ambient>0.55 0.35 0.16 1</ambient><diffuse>0.55 0.35 0.16 1</diffuse></material></visual>
        <collision name="w3_c"><pose>0 0.061 0.024 0 0 0</pose><geometry><box><size>0.13 0.008 0.048</size></box></geometry></collision>
        <visual name="w3_v"><pose>0 0.061 0.024 0 0 0</pose><geometry><box><size>0.13 0.008 0.048</size></box></geometry><material><ambient>0.52 0.32 0.14 1</ambient><diffuse>0.52 0.32 0.14 1</diffuse></material></visual>
        <collision name="w4_c"><pose>0 -0.061 0.024 0 0 0</pose><geometry><box><size>0.13 0.008 0.048</size></box></geometry></collision>
        <visual name="w4_v"><pose>0 -0.061 0.024 0 0 0</pose><geometry><box><size>0.13 0.008 0.048</size></box></geometry><material><ambient>0.52 0.32 0.14 1</ambient><diffuse>0.52 0.32 0.14 1</diffuse></material></visual>
      </link>
    </model>

    <!-- ARCHITECTURAL INTERIOR & FURNITURE -->
    <model name="house_architecture">
      <static>true</static>
      <link name="walls_link">
        <visual name="wall_1_main"><pose>0.0 1.65 1.15 0 0 0</pose><geometry><box><size>5.20 0.12 2.30</size></box></geometry><material><ambient>0.94 0.92 0.88 1</ambient><diffuse>0.94 0.92 0.88 1</diffuse><pbr><metal><roughness>0.85</roughness></metal></pbr></material></visual>
        <visual name="wall_1_skirt"><pose>0.0 1.58 0.06 0 0 0</pose><geometry><box><size>5.00 0.03 0.12</size></box></geometry><material><ambient>0.28 0.18 0.10 1</ambient><diffuse>0.32 0.20 0.12 1</diffuse></material></visual>
        <visual name="wall_1_crown"><pose>0.0 1.58 2.26 0 0 0</pose><geometry><box><size>5.00 0.04 0.08</size></box></geometry><material><ambient>0.98 0.97 0.95 1</ambient><diffuse>0.98 0.97 0.95 1</diffuse></material></visual>
        <visual name="door_casing"><pose>0.0 1.58 1.03 0 0 0</pose><geometry><box><size>1.06 0.04 2.06</size></box></geometry><material><ambient>0.24 0.14 0.08 1</ambient><diffuse>0.28 0.16 0.09 1</diffuse></material></visual>
        <visual name="door_slab"><pose>0.0 1.565 1.00 0 0 0</pose><geometry><box><size>0.92 0.045 2.00</size></box></geometry><material><ambient>0.46 0.26 0.13 1</ambient><diffuse>0.50 0.28 0.14 1</diffuse><pbr><metal><roughness>0.35</roughness></metal></pbr></material></visual>
        <visual name="dp1"><pose>-0.22 1.538 1.55 0 0 0</pose><geometry><box><size>0.30 0.015 0.55</size></box></geometry><material><ambient>0.38 0.21 0.10 1</ambient><diffuse>0.42 0.23 0.11 1</diffuse></material></visual>
        <visual name="dp2"><pose>0.22 1.538 1.55 0 0 0</pose><geometry><box><size>0.30 0.015 0.55</size></box></geometry><material><ambient>0.38 0.21 0.10 1</ambient><diffuse>0.42 0.23 0.11 1</diffuse></material></visual>
        <visual name="dp3"><pose>-0.22 1.538 0.65 0 0 0</pose><geometry><box><size>0.30 0.015 0.75</size></box></geometry><material><ambient>0.38 0.21 0.10 1</ambient><diffuse>0.42 0.23 0.11 1</diffuse></material></visual>
        <visual name="dp4"><pose>0.22 1.538 0.65 0 0 0</pose><geometry><box><size>0.30 0.015 0.75</size></box></geometry><material><ambient>0.38 0.21 0.10 1</ambient><diffuse>0.42 0.23 0.11 1</diffuse></material></visual>
        <visual name="door_plate"><pose>0.37 1.535 0.98 0 0 0</pose><geometry><box><size>0.045 0.015 0.16</size></box></geometry><material><ambient>0.85 0.68 0.22 1</ambient><diffuse>0.90 0.74 0.25 1</diffuse><pbr><metal><roughness>0.2</roughness><metalness>0.9</metalness></metal></pbr></material></visual>
        <visual name="door_lever"><pose>0.33 1.505 0.98 0 0 0</pose><geometry><box><size>0.11 0.022 0.022</size></box></geometry><material><ambient>0.88 0.72 0.24 1</ambient><diffuse>0.92 0.76 0.28 1</diffuse><pbr><metal><roughness>0.2</roughness><metalness>0.9</metalness></metal></pbr></material></visual>

        <visual name="wall_4_main"><pose>0.0 -2.55 1.15 0 0 0</pose><geometry><box><size>5.20 0.12 2.30</size></box></geometry><material><ambient>0.88 0.84 0.78 1</ambient><diffuse>0.88 0.84 0.78 1</diffuse><pbr><metal><roughness>0.85</roughness></metal></pbr></material></visual>
        <visual name="wall_4_skirt"><pose>0.0 -2.48 0.06 0 0 0</pose><geometry><box><size>5.00 0.03 0.12</size></box></geometry><material><ambient>0.28 0.18 0.10 1</ambient><diffuse>0.32 0.20 0.12 1</diffuse></material></visual>
        <visual name="wall_4_crown"><pose>0.0 -2.48 2.26 0 0 0</pose><geometry><box><size>5.00 0.04 0.08</size></box></geometry><material><ambient>0.98 0.97 0.95 1</ambient><diffuse>0.98 0.97 0.95 1</diffuse></material></visual>
        <visual name="art_frame"><pose>0.0 -2.47 1.52 0 0 0</pose><geometry><box><size>1.35 0.03 0.72</size></box></geometry><material><ambient>0.18 0.12 0.08 1</ambient><diffuse>0.20 0.14 0.09 1</diffuse></material></visual>
        <visual name="art_mat"><pose>0.0 -2.455 1.52 0 0 0</pose><geometry><box><size>1.25 0.02 0.62</size></box></geometry><material><ambient>0.96 0.95 0.92 1</ambient><diffuse>0.96 0.95 0.92 1</diffuse></material></visual>
        <visual name="art_canvas"><pose>0.0 -2.445 1.52 0 0 0</pose><geometry><box><size>1.05 0.02 0.44</size></box></geometry><material><ambient>0.72 0.38 0.24 1</ambient><diffuse>0.76 0.42 0.26 1</diffuse></material></visual>

        <visual name="wall_2_main"><pose>-2.55 -0.45 1.15 0 0 0</pose><geometry><box><size>0.12 4.30 2.30</size></box></geometry><material><ambient>0.92 0.90 0.86 1</ambient><diffuse>0.92 0.90 0.86 1</diffuse><pbr><metal><roughness>0.85</roughness></metal></pbr></material></visual>
        <visual name="wall_2_skirt"><pose>-2.48 -0.45 0.06 0 0 0</pose><geometry><box><size>0.03 4.20 0.12</size></box></geometry><material><ambient>0.28 0.18 0.10 1</ambient><diffuse>0.32 0.20 0.12 1</diffuse></material></visual>
        <visual name="wall_2_crown"><pose>-2.48 -0.45 2.26 0 0 0</pose><geometry><box><size>0.04 4.20 0.08</size></box></geometry><material><ambient>0.98 0.97 0.95 1</ambient><diffuse>0.98 0.97 0.95 1</diffuse></material></visual>
        <visual name="win1_frame"><pose>-2.47 -0.85 1.35 0 0 0</pose><geometry><box><size>0.05 1.32 1.10</size></box></geometry><material><ambient>0.24 0.16 0.10 1</ambient><diffuse>0.28 0.18 0.12 1</diffuse></material></visual>
        <visual name="win1_sill"><pose>-2.43 -0.85 0.78 0 0 0</pose><geometry><box><size>0.12 1.44 0.04</size></box></geometry><material><ambient>0.95 0.94 0.92 1</ambient><diffuse>0.95 0.94 0.92 1</diffuse></material></visual>
        <visual name="win1_glass"><pose>-2.45 -0.85 1.35 0 0 0</pose><geometry><box><size>0.02 1.20 0.98</size></box></geometry><material><ambient>0.68 0.86 0.98 1</ambient><diffuse>0.72 0.88 0.99 1</diffuse><specular>0.95 0.95 0.95 1</specular><pbr><metal><roughness>0.05</roughness><metalness>0.1</metalness></metal></pbr></material></visual>
        <visual name="win1_bar_h"><pose>-2.435 -0.85 1.35 0 0 0</pose><geometry><box><size>0.03 1.22 0.03</size></box></geometry><material><ambient>0.96 0.96 0.96 1</ambient><diffuse>0.96 0.96 0.96 1</diffuse></material></visual>
        <visual name="win1_bar_v"><pose>-2.435 -0.85 1.35 0 0 0</pose><geometry><box><size>0.03 0.03 1.00</size></box></geometry><material><ambient>0.96 0.96 0.96 1</ambient><diffuse>0.96 0.96 0.96 1</diffuse></material></visual>
        <visual name="win1_drape_l"><pose>-2.41 -0.16 1.22 0 0 0</pose><geometry><cylinder><radius>0.06</radius><length>1.65</length></cylinder></geometry><material><ambient>0.82 0.76 0.66 1</ambient><diffuse>0.85 0.79 0.68 1</diffuse></material></visual>
        <visual name="win1_drape_r"><pose>-2.41 -1.54 1.22 0 0 0</pose><geometry><cylinder><radius>0.06</radius><length>1.65</length></cylinder></geometry><material><ambient>0.82 0.76 0.66 1</ambient><diffuse>0.85 0.79 0.68 1</diffuse></material></visual>

        <visual name="wall_3_main"><pose>2.55 -0.45 1.15 0 0 0</pose><geometry><box><size>0.12 4.30 2.30</size></box></geometry><material><ambient>0.92 0.90 0.86 1</ambient><diffuse>0.92 0.90 0.86 1</diffuse><pbr><metal><roughness>0.85</roughness></metal></pbr></material></visual>
        <visual name="wall_3_skirt"><pose>2.48 -0.45 0.06 0 0 0</pose><geometry><box><size>0.03 4.20 0.12</size></box></geometry><material><ambient>0.28 0.18 0.10 1</ambient><diffuse>0.32 0.20 0.12 1</diffuse></material></visual>
        <visual name="wall_3_crown"><pose>2.48 -0.45 2.26 0 0 0</pose><geometry><box><size>0.04 4.20 0.08</size></box></geometry><material><ambient>0.98 0.97 0.95 1</ambient><diffuse>0.98 0.97 0.95 1</diffuse></material></visual>
        <visual name="win2_frame"><pose>2.47 -0.85 1.35 0 0 0</pose><geometry><box><size>0.05 1.32 1.10</size></box></geometry><material><ambient>0.24 0.16 0.10 1</ambient><diffuse>0.28 0.18 0.12 1</diffuse></material></visual>
        <visual name="win2_sill"><pose>2.43 -0.85 0.78 0 0 0</pose><geometry><box><size>0.12 1.44 0.04</size></box></geometry><material><ambient>0.95 0.94 0.92 1</ambient><diffuse>0.95 0.94 0.92 1</diffuse></material></visual>
        <visual name="win2_glass"><pose>2.45 -0.85 1.35 0 0 0</pose><geometry><box><size>0.02 1.20 0.98</size></box></geometry><material><ambient>0.68 0.86 0.98 1</ambient><diffuse>0.72 0.88 0.99 1</diffuse><specular>0.95 0.95 0.95 1</specular><pbr><metal><roughness>0.05</roughness><metalness>0.1</metalness></metal></pbr></material></visual>
        <visual name="win2_bar_h"><pose>2.435 -0.85 1.35 0 0 0</pose><geometry><box><size>0.03 1.22 0.03</size></box></geometry><material><ambient>0.96 0.96 0.96 1</ambient><diffuse>0.96 0.96 0.96 1</diffuse></material></visual>
        <visual name="win2_bar_v"><pose>2.435 -0.85 1.35 0 0 0</pose><geometry><box><size>0.03 0.03 1.00</size></box></geometry><material><ambient>0.96 0.96 0.96 1</ambient><diffuse>0.96 0.96 0.96 1</diffuse></material></visual>
        <visual name="win2_drape_l"><pose>2.41 -0.16 1.22 0 0 0</pose><geometry><cylinder><radius>0.06</radius><length>1.65</length></cylinder></geometry><material><ambient>0.82 0.76 0.66 1</ambient><diffuse>0.85 0.79 0.68 1</diffuse></material></visual>
        <visual name="win2_drape_r"><pose>2.41 -1.54 1.22 0 0 0</pose><geometry><cylinder><radius>0.06</radius><length>1.65</length></cylinder></geometry><material><ambient>0.82 0.76 0.66 1</ambient><diffuse>0.85 0.79 0.68 1</diffuse></material></visual>
      </link>
    </model>

    <model name="designer_rug">
      <static>true</static>
      <pose>0.0 -1.22 0.005 0 0 0</pose>
      <link name="rug_link">
        <visual name="rug_outer_gold"><pose>0 0 0.001 0 0 0</pose><geometry><box><size>1.98 0.96 0.003</size></box></geometry><material><ambient>0.84 0.70 0.38 1</ambient><diffuse>0.86 0.72 0.40 1</diffuse><pbr><metal><roughness>0.9</roughness></metal></pbr></material></visual>
        <visual name="rug_navy_guard"><pose>0 0 0.002 0 0 0</pose><geometry><box><size>1.88 0.86 0.003</size></box></geometry><material><ambient>0.14 0.18 0.28 1</ambient><diffuse>0.16 0.20 0.32 1</diffuse></material></visual>
        <visual name="rug_crimson_field"><pose>0 0 0.003 0 0 0</pose><geometry><box><size>1.76 0.74 0.003</size></box></geometry><material><ambient>0.68 0.11 0.14 1</ambient><diffuse>0.72 0.13 0.16 1</diffuse><pbr><metal><roughness>0.88</roughness></metal></pbr></material></visual>
        <visual name="rug_inner_gold"><pose>0 0 0.004 0 0 0</pose><geometry><box><size>1.15 0.42 0.003</size></box></geometry><material><ambient>0.86 0.74 0.44 1</ambient><diffuse>0.88 0.76 0.46 1</diffuse></material></visual>
        <visual name="rug_medallion"><pose>0 0 0.005 0 0 0</pose><geometry><box><size>0.95 0.28 0.003</size></box></geometry><material><ambient>0.48 0.07 0.09 1</ambient><diffuse>0.52 0.08 0.10 1</diffuse></material></visual>
        <visual name="rug_diamond"><pose>0 0 0.006 0 0 0</pose><geometry><box><size>0.35 0.14 0.003</size></box></geometry><material><ambient>0.92 0.86 0.72 1</ambient><diffuse>0.92 0.86 0.72 1</diffuse></material></visual>
{fringes_str}
      </link>
    </model>

    <model name="brown_leather_couch">
      <static>true</static>
      <pose>0.0 -2.02 0.0 0 0 0</pose>
      <link name="couch_link">
        <visual name="couch_mesh">
          <geometry><mesh><uri>model://sw_arm_description/meshes/couch_luxury.stl</uri></mesh></geometry>
          <material>
            <ambient>0.46 0.23 0.10 1</ambient>
            <diffuse>0.52 0.26 0.12 1</diffuse>
            <specular>0.45 0.35 0.25 1</specular>
            <pbr><metal><roughness>0.36</roughness><metalness>0.05</metalness></metal></pbr>
          </material>
        </visual>
        <visual name="f1"><pose>-0.88 0.32 0.04 0 0 0</pose><geometry><cylinder><radius>0.028</radius><length>0.08</length></cylinder></geometry><material><ambient>0.18 0.10 0.05 1</ambient><diffuse>0.20 0.12 0.06 1</diffuse></material></visual>
        <visual name="f2"><pose>0.88 0.32 0.04 0 0 0</pose><geometry><cylinder><radius>0.028</radius><length>0.08</length></cylinder></geometry><material><ambient>0.18 0.10 0.05 1</ambient><diffuse>0.20 0.12 0.06 1</diffuse></material></visual>
        <visual name="f3"><pose>-0.88 -0.32 0.04 0 0 0</pose><geometry><cylinder><radius>0.028</radius><length>0.08</length></cylinder></geometry><material><ambient>0.18 0.10 0.05 1</ambient><diffuse>0.20 0.12 0.06 1</diffuse></material></visual>
        <visual name="f4"><pose>0.88 -0.32 0.04 0 0 0</pose><geometry><cylinder><radius>0.028</radius><length>0.08</length></cylinder></geometry><material><ambient>0.18 0.10 0.05 1</ambient><diffuse>0.20 0.12 0.06 1</diffuse></material></visual>
      </link>
    </model>

    <model name="chair_2_left">
      <static>true</static>
      <pose>-1.45 -1.15 0.0 0 0 0.38</pose>
      <link name="chair_link">
        <visual name="chair_mesh">
          <geometry><mesh><uri>model://sw_arm_description/meshes/armchair_luxury.stl</uri></mesh></geometry>
          <material>
            <ambient>0.48 0.24 0.11 1</ambient>
            <diffuse>0.54 0.27 0.12 1</diffuse>
            <specular>0.45 0.35 0.25 1</specular>
            <pbr><metal><roughness>0.36</roughness><metalness>0.05</metalness></metal></pbr>
          </material>
        </visual>
      </link>
    </model>

    <model name="chair_1_right">
      <static>true</static>
      <pose>1.45 -1.15 0.0 0 0 -0.38</pose>
      <link name="chair_link">
        <visual name="chair_mesh">
          <geometry><mesh><uri>model://sw_arm_description/meshes/armchair_luxury.stl</uri></mesh></geometry>
          <material>
            <ambient>0.48 0.24 0.11 1</ambient>
            <diffuse>0.54 0.27 0.12 1</diffuse>
            <specular>0.45 0.35 0.25 1</specular>
            <pbr><metal><roughness>0.36</roughness><metalness>0.05</metalness></metal></pbr>
          </material>
        </visual>
      </link>
    </model>

    <model name="plant_1_left">
      <static>true</static>
      <pose>-1.82 -2.02 0.0 0 0 0.4</pose>
      <link name="plant_link">
        <visual name="pot_mesh">
          <geometry><mesh><uri>model://sw_arm_description/meshes/plant_pot.stl</uri></mesh></geometry>
          <material>
            <ambient>0.74 0.40 0.24 1</ambient>
            <diffuse>0.78 0.44 0.26 1</diffuse>
            <pbr><metal><roughness>0.55</roughness></metal></pbr>
          </material>
        </visual>
        <visual name="leaves_mesh">
          <geometry><mesh><uri>model://sw_arm_description/meshes/plant_leaves.stl</uri></mesh></geometry>
          <material>
            <ambient>0.14 0.48 0.18 1</ambient>
            <diffuse>0.18 0.58 0.22 1</diffuse>
            <specular>0.25 0.30 0.25 1</specular>
            <pbr><metal><roughness>0.45</roughness></metal></pbr>
          </material>
        </visual>
      </link>
    </model>

    <model name="plant_2_right">
      <static>true</static>
      <pose>1.82 -2.02 0.0 0 0 -0.7</pose>
      <link name="plant_link">
        <visual name="pot_mesh">
          <geometry><mesh><uri>model://sw_arm_description/meshes/plant_pot.stl</uri></mesh></geometry>
          <material>
            <ambient>0.74 0.40 0.24 1</ambient>
            <diffuse>0.78 0.44 0.26 1</diffuse>
            <pbr><metal><roughness>0.55</roughness></metal></pbr>
          </material>
        </visual>
        <visual name="leaves_mesh">
          <geometry><mesh><uri>model://sw_arm_description/meshes/plant_leaves.stl</uri></mesh></geometry>
          <material>
            <ambient>0.14 0.48 0.18 1</ambient>
            <diffuse>0.18 0.58 0.22 1</diffuse>
            <specular>0.25 0.30 0.25 1</specular>
            <pbr><metal><roughness>0.45</roughness></metal></pbr>
          </material>
        </visual>
      </link>
    </model>

    <model name="viewer_2_man">
      <static>true</static>
      <pose>-0.82 -0.10 0.0 0 0 0</pose>
      <link name="man_link">
        <visual name="shirt_mesh">
          <geometry><mesh><uri>model://sw_arm_description/meshes/man_shirt.stl</uri></mesh></geometry>
          <material><ambient>0.16 0.36 0.62 1</ambient><diffuse>0.20 0.42 0.70 1</diffuse><pbr><metal><roughness>0.75</roughness></metal></pbr></material>
        </visual>
        <visual name="trousers_mesh">
          <geometry><mesh><uri>model://sw_arm_description/meshes/man_trousers.stl</uri></mesh></geometry>
          <material><ambient>0.16 0.22 0.32 1</ambient><diffuse>0.18 0.25 0.36 1</diffuse><pbr><metal><roughness>0.80</roughness></metal></pbr></material>
        </visual>
        <visual name="shoe_l"><pose>0.03 0.095 0.04 0 0 0</pose><geometry><ellipsoid><radii>0.095 0.048 0.04</radii></ellipsoid></geometry><material><ambient>0.15 0.15 0.15 1</ambient><diffuse>0.18 0.18 0.18 1</diffuse></material></visual>
        <visual name="shoe_r"><pose>0.03 -0.095 0.04 0 0 0</pose><geometry><ellipsoid><radii>0.095 0.048 0.04</radii></ellipsoid></geometry><material><ambient>0.15 0.15 0.15 1</ambient><diffuse>0.18 0.18 0.18 1</diffuse></material></visual>
        <visual name="hand_l"><pose>0.03 0.23 0.76 0 0 0</pose><geometry><sphere><radius>0.040</radius></sphere></geometry><material><ambient>0.82 0.65 0.52 1</ambient><diffuse>0.85 0.68 0.55 1</diffuse></material></visual>
        <visual name="hand_r"><pose>0.03 -0.23 0.76 0 0 0</pose><geometry><sphere><radius>0.040</radius></sphere></geometry><material><ambient>0.82 0.65 0.52 1</ambient><diffuse>0.85 0.68 0.55 1</diffuse></material></visual>
        <visual name="neck"><pose>0.0 0.0 1.37 0 0 0</pose><geometry><cylinder><radius>0.044</radius><length>0.09</length></cylinder></geometry><material><ambient>0.82 0.65 0.52 1</ambient><diffuse>0.85 0.68 0.55 1</diffuse></material></visual>
        <visual name="head"><pose>0.0 0.0 1.49 0 0 0</pose><geometry><ellipsoid><radii>0.10 0.092 0.115</radii></ellipsoid></geometry><material><ambient>0.82 0.65 0.52 1</ambient><diffuse>0.85 0.68 0.55 1</diffuse></material></visual>
        <visual name="hair"><pose>-0.015 0.0 1.53 0 -0.15 0</pose><geometry><ellipsoid><radii>0.105 0.098 0.095</radii></ellipsoid></geometry><material><ambient>0.12 0.10 0.08 1</ambient><diffuse>0.14 0.12 0.10 1</diffuse></material></visual>
      </link>
    </model>

    <model name="viewer_1_woman">
      <static>true</static>
      <pose>0.82 -0.10 0.0 0 0 3.14159</pose>
      <link name="woman_link">
        <visual name="top_mesh">
          <geometry><mesh><uri>model://sw_arm_description/meshes/woman_top.stl</uri></mesh></geometry>
          <material><ambient>0.76 0.26 0.34 1</ambient><diffuse>0.82 0.30 0.38 1</diffuse><pbr><metal><roughness>0.75</roughness></metal></pbr></material>
        </visual>
        <visual name="trousers_mesh">
          <geometry><mesh><uri>model://sw_arm_description/meshes/woman_trousers.stl</uri></mesh></geometry>
          <material><ambient>0.20 0.20 0.24 1</ambient><diffuse>0.24 0.24 0.28 1</diffuse><pbr><metal><roughness>0.80</roughness></metal></pbr></material>
        </visual>
        <visual name="shoe_l"><pose>0.03 0.088 0.035 0 0 0</pose><geometry><ellipsoid><radii>0.085 0.042 0.035</radii></ellipsoid></geometry><material><ambient>0.20 0.14 0.14 1</ambient><diffuse>0.24 0.16 0.16 1</diffuse></material></visual>
        <visual name="shoe_r"><pose>0.03 -0.088 0.035 0 0 0</pose><geometry><ellipsoid><radii>0.085 0.042 0.035</radii></ellipsoid></geometry><material><ambient>0.20 0.14 0.14 1</ambient><diffuse>0.24 0.16 0.16 1</diffuse></material></visual>
        <visual name="hand_l"><pose>0.03 0.205 0.73 0 0 0</pose><geometry><sphere><radius>0.036</radius></sphere></geometry><material><ambient>0.84 0.67 0.54 1</ambient><diffuse>0.86 0.70 0.56 1</diffuse></material></visual>
        <visual name="hand_r"><pose>0.03 -0.205 0.73 0 0 0</pose><geometry><sphere><radius>0.036</radius></sphere></geometry><material><ambient>0.84 0.67 0.54 1</ambient><diffuse>0.86 0.70 0.56 1</diffuse></material></visual>
        <visual name="neck"><pose>0.0 0.0 1.29 0 0 0</pose><geometry><cylinder><radius>0.038</radius><length>0.09</length></cylinder></geometry><material><ambient>0.84 0.67 0.54 1</ambient><diffuse>0.86 0.70 0.56 1</diffuse></material></visual>
        <visual name="head"><pose>0.0 0.0 1.40 0 0 0</pose><geometry><ellipsoid><radii>0.094 0.086 0.108</radii></ellipsoid></geometry><material><ambient>0.84 0.67 0.54 1</ambient><diffuse>0.86 0.70 0.56 1</diffuse></material></visual>
        <visual name="hair"><pose>-0.015 0.0 1.43 0 -0.15 0</pose><geometry><ellipsoid><radii>0.098 0.092 0.095</radii></ellipsoid></geometry><material><ambient>0.18 0.11 0.07 1</ambient><diffuse>0.22 0.13 0.08 1</diffuse></material></visual>
        <visual name="hair_bun"><pose>-0.095 0.0 1.47 0 0 0</pose><geometry><sphere><radius>0.048</radius></sphere></geometry><material><ambient>0.18 0.11 0.07 1</ambient><diffuse>0.22 0.13 0.08 1</diffuse></material></visual>
      </link>
    </model>

  </world>
</sdf>
"""

for p in worlds_paths:
    if os.path.exists(os.path.dirname(p)):
        with open(p, "w") as f:
            f.write(house_sdf)

print("3. Updated pick_place_world.sdf with Opposite-Side Brown Basket & Tuned Physics!")
