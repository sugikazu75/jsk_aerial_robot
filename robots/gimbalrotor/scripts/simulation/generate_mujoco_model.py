#!/usr/bin/env python3
"""Generate this package's MuJoCo model and apply its joint attributes locally.

Per model (lists parallel to filename) in the configuration:
  * xacro_args: arguments of xacro (e.g. "variant:=parallel_gripper"); mujoco_model_generator.py
    runs xacro without arguments, so the model is expanded here first
  * joint_attributes: MJCF attributes of joints
URDF mimic joints, which the MuJoCo URDF parser ignores, are coupled by equality constraints.
"""

import os
import shlex
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET

import rospkg
import yaml


def add_mimic_equalities(tree, urdf_path):
    root = tree.getroot()
    mimics = []
    for joint in ET.parse(urdf_path).getroot().findall("joint"):
        mimic = joint.find("mimic")
        if mimic is not None:
            mimics.append((joint.get("name"), mimic.get("joint"),
                           float(mimic.get("multiplier", 1.0)), float(mimic.get("offset", 0.0))))
    if not mimics:
        return
    equality = root.find("equality")
    if equality is None:
        equality = ET.SubElement(root, "equality")
    for name, master, multiplier, offset in mimics:
        ET.SubElement(equality, "joint", {"name": name + "_mimic", "joint1": name, "joint2": master,
                                          "polycoef": "%g %g 0 0 0" % (offset, multiplier)})


def main(config_path):
    with open(config_path) as stream:
        config = yaml.safe_load(stream)
    packages = rospkg.RosPack()
    with tempfile.TemporaryDirectory() as workdir:
        # expand the models with xacro arguments here; the generator takes them as plain URDF
        generator_config = yaml.safe_load(yaml.safe_dump(config))
        for package in config["package"]:
            model_config = config[package]
            filenames = model_config["filename"]
            xacro_args = model_config.get("xacro_args", ["" for _ in filenames])
            if len(xacro_args) != len(filenames):
                raise ValueError("xacro_args and filename must have the same length")
            for index, (filename, args) in enumerate(zip(filenames, xacro_args)):
                if not args:
                    continue
                expanded = os.path.join(workdir, filename + ".urdf")
                with open(expanded, "w") as output:
                    subprocess.run(["rosrun", "xacro", "xacro",
                                    os.path.join(packages.get_path(package), model_config["input"][index])]
                                   + shlex.split(args), stdout=output, check=True)
                generator_config[package]["input"][index] = expanded  # absolute: os.path.join keeps it
        generator_config_path = os.path.join(workdir, "mujoco_model.yaml")
        with open(generator_config_path, "w") as stream:
            yaml.safe_dump(generator_config, stream)
        subprocess.run(["rosrun", "mujoco_ros_utils", "mujoco_model_generator.py", generator_config_path],
                       check=True)
    for package in config["package"]:
        model_config = config[package]
        filenames = model_config["filename"]
        attributes = model_config.get("joint_attributes", [{} for _ in filenames])
        if len(attributes) != len(filenames) or len(model_config["input"]) != len(filenames):
            raise ValueError("input, filename and joint_attributes must have the same length")
        for filename, joint_attributes in zip(filenames, attributes):
            path = os.path.join(packages.get_path(package), "mujoco", filename, "robot.xml")
            tree = ET.parse(path)
            add_mimic_equalities(tree, os.path.join(os.path.dirname(path), "robot.urdf"))
            found = set()
            for joint in tree.iter("joint"):
                name = joint.get("name")
                if name in joint_attributes:
                    for key, value in joint_attributes[name].items():
                        joint.set(key, str(value))
                    found.add(name)
            missing = set(joint_attributes) - found
            if missing:
                raise ValueError("%s: missing MuJoCo joints %s" % (path, sorted(missing)))
            tree.write(path, encoding="unicode", xml_declaration=True)


if __name__ == "__main__":
    if len(sys.argv) != 2:
        raise SystemExit("usage: generate_mujoco_model.py CONFIG.yaml")
    main(sys.argv[1])
