"""The link lengths in kinematics.py must be the joint offsets of the URDF the simulation uses."""
import os
import subprocess
import xml.etree.ElementTree as ET

import pytest

from lab3_pick_place import kinematics


def urdf_offsets():
    try:
        from ament_index_python.packages import get_package_share_directory
        share = get_package_share_directory("lab3_arm_description")
    except Exception:
        pytest.skip("lab3_arm_description not built/sourced")
    xml = subprocess.run(["xacro", os.path.join(share, "urdf", "lab3_arm.urdf.xacro")],
                         check=True, capture_output=True, text=True).stdout
    return {j.get("name"): float(j.find("origin").get("xyz").split()[2]) for j in ET.fromstring(xml).iter("joint")}


def test_link_lengths_match_urdf():
    z = urdf_offsets()
    assert z["joint1"] == pytest.approx(kinematics.BASE)
    assert z["joint2"] == pytest.approx(kinematics.L1)
    assert z["joint3"] == pytest.approx(kinematics.L2)
    assert z["joint4"] == pytest.approx(kinematics.L3)
    assert z["ee_tip_joint"] == pytest.approx(kinematics.EE)
