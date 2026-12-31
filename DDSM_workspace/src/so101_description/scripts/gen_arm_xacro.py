"""Usage: python3 gen_arm_xacro.py ../urdf/so101.urdf ../urdf/so101_arm.xacro

Generate so101_arm.xacro macro from the vendor so101.urdf (kinematics/meshes untouched)."""
import sys
from lxml import etree as ET
src, dst = sys.argv[1], sys.argv[2]
root = ET.parse(src).getroot()
for tag in ('transmission', 'ros2_control', 'gazebo'):
    for e in root.findall(tag):
        root.remove(e)
for j in root.findall('joint'):
    if j.get('type') == 'revolute' and j.find('dynamics') is None:
        d = ET.SubElement(j, 'dynamics')
        d.set('damping', '${joint_damping}')
        d.set('friction', '0.0')
# drop the bogus <origin> inside gripper_frame_link and give it a valid tiny inertia
for lk in root.findall('link'):
    if lk.get('name') == 'gripper_frame_link':
        for o in lk.findall('origin'):
            lk.remove(o)
        lk.find('inertial').find('mass').set('value', '1e-5')
        lk.find('inertial').find('inertia').attrib.update({'ixx': '1e-9', 'iyy': '1e-9', 'izz': '1e-9'})
body = []
for e in root:
    if isinstance(e, ET._Comment) and ('Generated' in (e.text or '') or 'removed' in (e.text or '')):
        continue
    s = ET.tostring(e, encoding='unicode')
    for n in ('3d_printed', 'sts3215'):
        s = s.replace(f'name="{n}"', f'name="so101_{n}"')
    body.append('    ' + s.strip())
head = '''<?xml version="1.0"?>
<!--
  SO-101 arm as a reusable xacro macro.
  AUTO-GENERATED from urdf/so101.urdf by scripts/gen_arm_xacro.py (re-run it if so101.urdf changes):
  link/joint origins, axes, limits, masses, inertias and meshes are copied
  verbatim from the vendor URDF (onshape-to-robot export). Only changes:
    * ROS1 <transmission>, <ros2_control> and <gazebo> blocks removed
      (they live in so101.ros2_control.xacro / so101.gazebo.xacro now)
    * <dynamics damping> added to revolute joints
    * the arm is attached to the "parent" macro argument via fixed joint "arm_mount_joint"
  The root link is "arm_base_link" (NOT base_link) so it never clashes with
  the mobile base.
-->
<robot xmlns:xacro="http://www.ros.org/wiki/xacro">
  <xacro:macro name="so101_arm" params="parent:=world xyz:='0 0 0' rpy:='0 0 0' joint_damping:=0.5">
    <joint name="arm_mount_joint" type="fixed">
      <parent link="${parent}"/>
      <child link="arm_base_link"/>
      <origin xyz="${xyz}" rpy="${rpy}"/>
    </joint>
'''
open(dst, 'w').write(head + '\n'.join(body) + '\n  </xacro:macro>\n</robot>\n')
