"""A made-up arm URDF for tests (Seeed's URDF is not in this repository).

Also used by the ROS 2 teleop test."""

# A made-up 6-joint arm with the B601's joint layout (yaw, pitch, pitch,
# pitch, yaw, roll), an end_link and one gripper-like prismatic joint.
TOY_JOINTS = [
    # name, xyz, axis, lower, upper
    ("joint1", "0 0 0.08", "0 0 1", -2.6, 2.6),
    ("joint2", "0 0 0.06", "0 1 0", -3.0, 0.1),
    ("joint3", "0.26 0 0", "0 1 0", -3.2, 0.1),
    ("joint4", "0.24 0 0", "0 1 0", -1.5, 1.6),
    ("joint5", "0.08 0 0", "0 0 1", -1.6, 1.6),
    ("joint6", "0.04 0 0", "1 0 0", -2.3, 2.3),
]


# Collision boxes (size, centre in the link), for toy_urdf_text(collision=True).
# At all zeros the arm lies straight out along x at z 0.14 and only joined
# links touch.
TOY_BOXES = {
    "base_link": ("0.12 0.12 0.08", "0 0 0.04"),
    "link1": ("0.06 0.06 0.06", "0 0 0.03"),
    "link2": ("0.22 0.04 0.04", "0.13 0 0"),
    "link3": ("0.20 0.04 0.04", "0.12 0 0"),
    "link4": ("0.06 0.04 0.04", "0.04 0 0"),
    "link5": ("0.03 0.03 0.03", "0.02 0 0"),
    "link6": ("0.10 0.03 0.03", "0.06 0 0"),
    "end_link": ("0.02 0.06 0.04", "0 0 0"),
    "finger_link": ("0.02 0.01 0.03", "0.01 0 0"),
}


def toy_urdf_text(collision: bool = False) -> str:
    links = ["base_link"] + [f"link{i}" for i in range(1, 7)] + ["end_link", "finger_link"]
    out = ['<robot name="toy_arm">']
    for link in links:
        shape = ""
        if collision:
            size, centre = TOY_BOXES[link]
            shape = (
                f'<collision><origin xyz="{centre}" rpy="0 0 0"/>'
                f'<geometry><box size="{size}"/></geometry></collision>'
            )
        out.append(
            f'<link name="{link}"><inertial><mass value="0.5"/>'
            '<inertia ixx="1e-3" iyy="1e-3" izz="1e-3" ixy="0" ixz="0" iyz="0"/></inertial>'
            f"{shape}</link>"
        )
    parent = "base_link"
    for i, (name, xyz, axis, lower, upper) in enumerate(TOY_JOINTS, start=1):
        out.append(
            f'<joint name="{name}" type="revolute"><parent link="{parent}"/>'
            f'<child link="link{i}"/><origin xyz="{xyz}" rpy="0 0 0"/><axis xyz="{axis}"/>'
            f'<limit lower="{lower}" upper="{upper}" effort="10" velocity="5"/></joint>'
        )
        parent = f"link{i}"
    out.append(
        '<joint name="end_joint" type="fixed"><parent link="link6"/><child link="end_link"/>'
        '<origin xyz="0.12 0 0" rpy="0 0 0"/></joint>'
        '<joint name="finger" type="prismatic"><parent link="end_link"/>'
        '<child link="finger_link"/><axis xyz="0 1 0"/>'
        '<limit lower="0" upper="0.05" effort="5" velocity="0.1"/></joint>'
    )
    out.append("</robot>")
    return "\n".join(out)
