import json
import math
import os
import struct
import xml.etree.ElementTree as ET

BASE_DIR = "/home/adam/workspace/urdf_export"
MESH_DIR = os.path.join(BASE_DIR, "meshes")
URDF_PATH = os.path.join(BASE_DIR, "RC_Car_Assembly_ultrasonic_camera.urdf")

with open(os.path.join(MESH_DIR, "urdf_metadata.json")) as f:
    meta = json.load(f)["components"]


def sw_to_ros(x, y, z):
    # SolidWorks: +Z forward, +X left (from behind looking forward), +Y up
    # ROS REP-103: +X forward, +Y left, +Z up  (det = +1)
    return (z, x, y)


def box_center_ros(comp_key):
    b = meta[comp_key]["box_m"]
    cx = 0.5 * (b[0] + b[3])
    cy = 0.5 * (b[1] + b[4])
    cz = 0.5 * (b[2] + b[5])
    return sw_to_ros(cx, cy, cz)


def transform_stl(src_path, dst_path, offset_ros):
    ox, oy, oz = offset_ros
    with open(src_path, "rb") as fin:
        header = fin.read(80)
        ntri = struct.unpack("<I", fin.read(4))[0]
        raw = fin.read(50 * ntri)

    out_buf = bytearray(84 + 50 * ntri)
    out_buf[:80] = header
    struct.pack_into("<I", out_buf, 80, ntri)

    for i in range(ntri):
        off = i * 50
        vals = struct.unpack_from("<12fH", raw, off)
        nx, ny, nz = sw_to_ros(vals[0], vals[1], vals[2])
        v1 = sw_to_ros(vals[3], vals[4], vals[5])
        v2 = sw_to_ros(vals[6], vals[7], vals[8])
        v3 = sw_to_ros(vals[9], vals[10], vals[11])
        struct.pack_into(
            "<12fH",
            out_buf,
            84 + off,
            nx, ny, nz,
            v1[0] - ox, v1[1] - oy, v1[2] - oz,
            v2[0] - ox, v2[1] - oy, v2[2] - oz,
            v3[0] - ox, v3[1] - oy, v3[2] - oz,
            vals[12],
        )

    with open(dst_path, "wb") as fout:
        fout.write(out_buf)

    # Remove uppercase .STL if dst_path differs only in case or name
    if os.path.abspath(src_path) != os.path.abspath(dst_path) and os.path.exists(src_path):
        os.remove(src_path)


def box_inertia(mass, sx, sy, sz):
    ixx = (1.0 / 12.0) * mass * (sy * sy + sz * sz)
    iyy = (1.0 / 12.0) * mass * (sx * sx + sz * sz)
    izz = (1.0 / 12.0) * mass * (sx * sx + sy * sy)
    return ixx, iyy, izz


def add_inertial(link_el, mass, com_xyz, ixx, iyy, izz):
    inertial = ET.SubElement(link_el, "inertial")
    ET.SubElement(inertial, "origin", {
        "xyz": f"{com_xyz[0]:.6f} {com_xyz[1]:.6f} {com_xyz[2]:.6f}",
        "rpy": "0 0 0",
    })
    ET.SubElement(inertial, "mass", {"value": f"{mass:.6f}"})
    ET.SubElement(inertial, "inertia", {
        "ixx": f"{ixx:.8f}", "ixy": "0", "ixz": "0",
        "iyy": f"{iyy:.8f}", "iyz": "0",
        "izz": f"{izz:.8f}",
    })


def add_visual_collision(link_el, mesh_rel_path, color_rgba="0.72 0.75 0.78 1.0"):
    for tag in ("visual", "collision"):
        el = ET.SubElement(link_el, tag)
        ET.SubElement(el, "origin", {"xyz": "0 0 0", "rpy": "0 0 0"})
        geom = ET.SubElement(el, "geometry")
        ET.SubElement(geom, "mesh", {"filename": mesh_rel_path, "scale": "1 1 1"})
        if tag == "visual":
            mat = ET.SubElement(el, "material", {"name": f"{link_el.attrib['name']}_mat"})
            ET.SubElement(mat, "color", {"rgba": color_rgba})


# Exact joint origins in ROS coordinates (from SolidWorks assembly)
# Wheels (centers of wheel bounding boxes)
fl_wheel_origin = box_center_ros("Front_Steering_Assembly-1/WHEEL 68mm BLUE-1")
fr_wheel_origin = box_center_ros("Front_Steering_Assembly-1/WHEEL 68mm BLUE-2")
rl_wheel_origin = box_center_ros("Wheel + motor + bracket-1/WHEEL 68mm BLUE-1")
rr_wheel_origin = box_center_ros("Wheel + motor + bracket-2/WHEEL 68mm BLUE-1")

# Ultrasonic yoke/sensor assembly (origin at current yoke center in ROS)
yoke_origin = box_center_ros("HCSR04_Tilt_Yoke-1")

# Webcam slider (origin at slider bottom-center: X_sw=0, Y_sw=0.120, Z_sw=0.109 -> ROS (0.109, 0, 0.120))
slider_origin = sw_to_ros(0.0, 0.120, 0.109)

# Webcam tilt head (child of webcam_slider_link; pivot at X_sw=0, Y_sw=0.156, Z_sw=0.126 -> ROS (0.126, 0, 0.156))
tilt_world_origin = sw_to_ros(0.0, 0.156, 0.126)
tilt_rel_origin = (
    tilt_world_origin[0] - slider_origin[0],
    tilt_world_origin[1] - slider_origin[1],
    tilt_world_origin[2] - slider_origin[2],
)

links_spec = [
    ("base_link", "base_link.STL", "base_link.stl", (0.0, 0.0, 0.0), 1.45, (0.28, 0.22, 0.10), "0.70 0.72 0.75 1.0"),
    ("front_left_wheel_link", "front_left_wheel_link.STL", "front_left_wheel_link.stl", fl_wheel_origin, 0.065, (0.068, 0.026, 0.068), "0.15 0.18 0.22 1.0"),
    ("front_right_wheel_link", "front_right_wheel_link.STL", "front_right_wheel_link.stl", fr_wheel_origin, 0.065, (0.068, 0.026, 0.068), "0.15 0.18 0.22 1.0"),
    ("rear_left_wheel_link", "rear_left_wheel_link.STL", "rear_left_wheel_link.stl", rl_wheel_origin, 0.065, (0.068, 0.026, 0.068), "0.15 0.18 0.22 1.0"),
    ("rear_right_wheel_link", "rear_right_wheel_link.STL", "rear_right_wheel_link.stl", rr_wheel_origin, 0.065, (0.068, 0.026, 0.068), "0.15 0.18 0.22 1.0"),
    ("ultrasonic_yoke_link", "ultrasonic_yoke_link.STL", "ultrasonic_yoke_link.stl", yoke_origin, 0.035, (0.045, 0.052, 0.026), "0.25 0.55 0.85 1.0"),
    ("webcam_slider_link", "webcam_slider_link.STL", "webcam_slider_link.stl", slider_origin, 0.025, (0.033, 0.033, 0.042), "0.55 0.58 0.62 1.0"),
    ("webcam_tilt_link", "webcam_tilt_link.STL", "webcam_tilt_link.stl", tilt_world_origin, 0.095, (0.090, 0.077, 0.060), "0.20 0.22 0.25 1.0"),
]

robot = ET.Element("robot", {"name": "RC_Car_Assembly_ultrasonic_camera"})

for name, src_stl, dst_stl, world_origin, mass, dims, rgba in links_spec:
    transform_stl(os.path.join(MESH_DIR, src_stl), os.path.join(MESH_DIR, dst_stl), world_origin)
    link_el = ET.SubElement(robot, "link", {"name": name})
    ixx, iyy, izz = box_inertia(mass, *dims)
    add_inertial(link_el, mass, (0.0, 0.0, 0.0), ixx, iyy, izz)
    add_visual_collision(link_el, f"meshes/{dst_stl}", rgba)


def add_joint(jname, jtype, parent, child, origin_xyz, axis_xyz=None, limit=None):
    j = ET.SubElement(robot, "joint", {"name": jname, "type": jtype})
    ET.SubElement(j, "parent", {"link": parent})
    ET.SubElement(j, "child", {"link": child})
    ET.SubElement(j, "origin", {
        "xyz": f"{origin_xyz[0]:.6f} {origin_xyz[1]:.6f} {origin_xyz[2]:.6f}",
        "rpy": "0 0 0",
    })
    if axis_xyz is not None:
        ET.SubElement(j, "axis", {"xyz": f"{axis_xyz[0]} {axis_xyz[1]} {axis_xyz[2]}"})
    if limit is not None:
        ET.SubElement(j, "limit", {k: str(v) for k, v in limit.items()})


# Wheel continuous joints (axis +Y left in ROS)
add_joint("front_left_wheel_joint", "continuous", "base_link", "front_left_wheel_link", fl_wheel_origin, (0, 1, 0))
add_joint("front_right_wheel_joint", "continuous", "base_link", "front_right_wheel_link", fr_wheel_origin, (0, 1, 0))
add_joint("rear_left_wheel_joint", "continuous", "base_link", "rear_left_wheel_link", rl_wheel_origin, (0, 1, 0))
add_joint("rear_right_wheel_joint", "continuous", "base_link", "rear_right_wheel_link", rr_wheel_origin, (0, 1, 0))

# Ultrasonic vertical slider joint (50 mm travel along +Z up)
add_joint(
    "ultrasonic_height_joint", "prismatic", "base_link", "ultrasonic_yoke_link", yoke_origin, (0, 0, 1),
    {"lower": "-0.020", "upper": "0.030", "effort": "10.0", "velocity": "0.2"},
)

# Webcam vertical slider joint (80-120 mm above axle bridge -> +/- 20 mm around 100 mm nominal)
add_joint(
    "webcam_height_joint", "prismatic", "base_link", "webcam_slider_link", slider_origin, (0, 0, 1),
    {"lower": "-0.020", "upper": "0.020", "effort": "10.0", "velocity": "0.2"},
)

# Webcam pitch tilt joint (90 deg horizontal = 0 rad, 30 deg from vertical = +60 deg = +1.0472 rad downward pitch around +Y)
add_joint(
    "webcam_tilt_joint", "revolute", "webcam_slider_link", "webcam_tilt_link", tilt_rel_origin, (0, 1, 0),
    {"lower": "0.0", "upper": f"{math.radians(60.0):.6f}", "effort": "5.0", "velocity": "1.0"},
)

# Sensor reference frames (frame-only links)
ET.SubElement(robot, "link", {"name": "ultrasonic_sensor_frame"})
add_joint("ultrasonic_sensor_frame_joint", "fixed", "ultrasonic_yoke_link", "ultrasonic_sensor_frame", (0.030, 0.0, 0.0))

ET.SubElement(robot, "link", {"name": "camera_link"})
add_joint("camera_link_joint", "fixed", "webcam_tilt_link", "camera_link", (0.084, 0.0, 0.044))

ET.SubElement(robot, "link", {"name": "camera_optical_frame"})
j_opt = ET.SubElement(robot, "joint", {"name": "camera_optical_joint", "type": "fixed"})
ET.SubElement(j_opt, "parent", {"link": "camera_link"})
ET.SubElement(j_opt, "child", {"link": "camera_optical_frame"})
ET.SubElement(j_opt, "origin", {"xyz": "0 0 0", "rpy": f"{-math.pi/2:.6f} 0 {-math.pi/2:.6f}"})

tree = ET.ElementTree(robot)
ET.indent(tree, space="  ")
tree.write(URDF_PATH, encoding="unicode", xml_declaration=True)
print(f"Wrote {URDF_PATH}")
