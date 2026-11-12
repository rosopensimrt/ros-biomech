#!/usr/bin/env python3
"""Publish the static TFs <tf_prefix>/<foot> -> <tf_prefix>/<side>_foot_center from the model geometry.

Replaces the fixed offset (insole_length/2.25, -insole_distance_from_foot, +-height/1.8/100) with the
offline mapping rule (insoleToOpenSimID_global.m / "Insole COP Mapping v9"):
  - insole heel (cop1 = heel_cop1, default -0.426) at the most posterior point of the foot mesh,
  - insole long axis at the medio-lateral centre of the sole,
  - insole plane at the bottom of the foot mesh (minus ~insole_below_sole),
  - no rotation.
foot_center is the insole centre (cop1 = cop2 = 0), so its x = heel_x - heel_cop1 * insole_length.

Steps:
 1. model type (gait2392 / amputee_r / amputee_l) from the foot body names, cross-checked with the
    IMU yaml file name and the IMU list if given (~model_type overrides).
 2. generic (unscaled) landmarks for that type from config/generic_foot_landmarks.yaml.
 3. scale of the actual foot segment = actual mesh scale factors / generic mesh scale factors
    (per body axis), read from the .osim file. Cross-checked with the toes (mtp) joint location.
 4. landmarks * scale -> foot_center, published as one latched static TF message.
Only reads the .osim XML (no OpenSim needed at runtime).
"""
import os
import xml.etree.ElementTree as ET

import numpy as np
import rospy
import rospkg
import tf2_ros
import yaml
from geometry_msgs.msg import TransformStamped

FEET_TO_TYPE = {
    ("calcn_l", "calcn_r"): "gait2392",
    ("calcn_l", "foot_r"): "amputee_r",
    ("foot_l", "calcn_r"): "amputee_l",
}
IMU_YAML_TO_TYPE = {"imus2392.yaml": "gait2392", "imusAmputeeR.yaml": "amputee_r", "imusAmputeeL.yaml": "amputee_l"}


def type_from_imu_list(imu_list):
    s = set(imu_list or [])
    if {"pylon_r", "foot_r"} & s:
        return "amputee_r"
    if {"pylon_l", "foot_l"} & s:
        return "amputee_l"
    return "gait2392" if s else None


def rot_xyz_body_fixed(a, b, c):
    """OpenSim PhysicalOffsetFrame orientation: body-fixed x-y-z rotation sequence"""
    ca, sa, cb, sb, cc, sc = np.cos(a), np.sin(a), np.cos(b), np.sin(b), np.cos(c), np.sin(c)
    Rx = np.array([[1, 0, 0], [0, ca, -sa], [0, sa, ca]])
    Ry = np.array([[cb, 0, sb], [0, 1, 0], [-sb, 0, cb]])
    Rz = np.array([[cc, -sc, 0], [sc, cc, 0], [0, 0, 1]])
    return Rx @ Ry @ Rz


def vec(text):
    return np.array([float(v) for v in text.split()])


def find_body(root, name):
    for b in root.iter("Body"):
        if b.get("name") == name:
            return b
    return None


def mesh_scale_in_body(body):
    """scale factors of the first mesh of the body, expressed along the body axes"""
    # meshes attached directly to the body
    ag = body.find("attached_geometry")
    if ag is not None:
        for m in ag.iter("Mesh"):
            return vec(m.findtext("scale_factors", "1 1 1"))
    # meshes attached to offset frames owned by the body (e.g. prosthetic feet)
    for fr in body.iter("PhysicalOffsetFrame"):
        ag = fr.find("attached_geometry")
        if ag is None:
            continue
        for m in ag.iter("Mesh"):
            R = rot_xyz_body_fixed(*vec(fr.findtext("orientation", "0 0 0")))
            return np.abs(R) @ vec(m.findtext("scale_factors", "1 1 1"))
    return None


def mtp_x_in_body(root, body_name):
    """x of the child (toes) joint location in this body, or None"""
    for j in root.iter():
        if not j.tag.endswith("Joint") or j.find("frames") is None:
            continue
        parent_socket = j.findtext("socket_parent_frame", "")
        for fr in j.find("frames").iter("PhysicalOffsetFrame"):
            if fr.get("name") == parent_socket and fr.findtext("socket_parent", "").endswith(body_name):
                return float(vec(fr.findtext("translation", "0 0 0"))[0])
    return None


def main():
    rospy.init_node("insole_placement_from_model")
    tf_prefix = rospy.get_param("~tf_prefix", "ik")
    feet = {"left": rospy.get_param("~foot_left_name", "calcn_l"),
            "right": rospy.get_param("~foot_right_name", "calcn_r")}
    L = float(rospy.get_param("~insole_length", 0.2742))
    heel_cop1 = float(rospy.get_param("~heel_cop1", -0.426))
    below_sole = float(rospy.get_param("~insole_below_sole", 0.0))
    tol = float(rospy.get_param("~scale_check_tolerance", 0.05))
    model_file = rospy.get_param("~model_file", "") or rospy.get_param("/rqt_acquisition/model_path", "")
    default_table = os.path.join(rospkg.RosPack().get_path("insoles_description"), "config", "generic_foot_landmarks.yaml")
    table = yaml.safe_load(open(rospy.get_param("~generic_landmarks_file", default_table)))

    # 1. model type
    mtype = rospy.get_param("~model_type", "auto")
    from_feet = FEET_TO_TYPE.get((feet["left"], feet["right"]))
    if mtype == "auto":
        mtype = from_feet
    # set by FlexBE (GRF_names_setter in acquire_everything) right before this node is launched
    imu_yaml = os.path.basename(rospy.get_param("~imu_yaml_file", rospy.get_param("/insole_placement/imu_yaml_file", "")))
    imu_list = rospy.get_param("~imu_list", rospy.get_param("/insole_placement/imu_list", []))
    for src, t in (("imu_yaml_file " + imu_yaml, IMU_YAML_TO_TYPE.get(imu_yaml)),
                   ("imu_list", type_from_imu_list(imu_list))):
        if t and mtype and t != mtype:
            rospy.logwarn(f"[insole placement] model type '{mtype}' (from foot names {feet}) disagrees with {src} -> '{t}'. Check FlexBE settings.")
    if mtype not in table:
        rospy.logfatal(f"[insole placement] cannot infer model type from foot names {feet} (known: {list(FEET_TO_TYPE)}). Set ~model_type.")
        raise SystemExit(1)

    root = None
    if model_file and os.path.exists(model_file):
        root = ET.parse(model_file).getroot()
    else:
        rospy.logwarn(f"[insole placement] model file '{model_file}' not found: using UNSCALED generic {mtype} landmarks.")

    br = tf2_ros.StaticTransformBroadcaster()
    tfs, summary = [], []
    for side in ("left", "right"):
        g = table[mtype][side]
        body = feet[side]
        if g["body"] != body:
            rospy.logwarn(f"[insole placement] {side}: generic {mtype} foot is {g['body']} but FlexBE foot is {body}.")
        # 3. segment scale from the model geometry
        scale = np.ones(3)
        if root is not None:
            b = find_body(root, body)
            if b is None:
                rospy.logfatal(f"[insole placement] body '{body}' not found in {model_file}")
                raise SystemExit(1)
            ms = mesh_scale_in_body(b)
            if ms is None:
                rospy.logwarn(f"[insole placement] {body}: no mesh found, assuming unscaled foot.")
            else:
                scale = ms / np.array(g["mesh_scale"], dtype=float)
            mx = mtp_x_in_body(root, body)
            if g.get("mtp_x") and mx is not None:
                r = mx / g["mtp_x"]
                if abs(r - scale[0]) > tol:
                    rospy.logwarn(f"[insole placement] {body}: mesh length scale {scale[0]:.3f} but toes-joint "
                                  f"distance scale {r:.3f}. Mesh and joints were not scaled consistently; using mesh scale.")
        # 4. insole centre in the foot body frame
        heel = scale[0] * g["heel_x"]
        center = np.array([heel - heel_cop1 * L,
                           scale[1] * g["sole_y"] - below_sole,
                           scale[2] * g["sole_z"]])
        t = TransformStamped()
        t.header.stamp = rospy.Time.now()
        t.header.frame_id = f"{tf_prefix}/{body}"
        t.child_frame_id = f"{tf_prefix}/{side}_foot_center"
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = center
        t.transform.rotation.w = 1.0
        tfs.append(t)
        rospy.set_param(f"~{side}/center", center.tolist())
        rospy.set_param(f"~{side}/scale", scale.tolist())
        summary.append(f"  {side:5s} {body:8s} scale(x,y,z)=({scale[0]:.3f},{scale[1]:.3f},{scale[2]:.3f}) "
                       f"heel_x={heel*100:+.1f} cm -> insole centre [x fwd, y up, z right] = "
                       f"[{center[0]*100:+.1f}, {center[1]*100:+.1f}, {center[2]*100:+.1f}] cm")
    br.sendTransform(tfs)
    rospy.set_param("~model_type", mtype)
    rospy.loginfo(f"[insole placement] model type {mtype}, model {model_file or '(generic)'}, insole length "
                  f"{L*100:.1f} cm, heel at cop1={heel_cop1}\n" + "\n".join(summary))
    rospy.spin()


if __name__ == "__main__":
    main()
