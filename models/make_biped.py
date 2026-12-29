"""Writes models/biped.xml and control-cpp/include/rb/biped_model.hpp from one table of dimensions.

The robot is an original design: a trunk on two legs with five joints each. The control engine gets its nominal
masses and lengths from the same table, so that both sides cannot drift apart. `python models/make_biped.py`
"""

from pathlib import Path

HERE = Path(__file__).parent
HIP, THIGH, SHANK, ANKLE = 0.09, 0.34, 0.34, 0.06          # half hip width, lengths, height of the ankle over the sole, m
FOOT = (0.11, 0.05)                                        # half length and half width of the sole, m
FOOT_X = 0.015                                             # the sole is a little further to the front than the ankle
TRUNK, TRUNK_COM = 14.0, 0.20                              # kg, height of its centre over the hips, m
M_THIGH, M_SHANK, M_FOOT = 3.2, 2.4, 0.9
KNEE = 0.45                                                # bend of the knee when standing, rad
# name, axis, torque limit N m, range rad, armature kg m2
JOINTS = [("hip_roll", "1 0 0", 90, "-0.6 0.6", 0.03), ("hip_pitch", "0 1 0", 110, "-1.6 0.8", 0.03),
          ("knee", "0 1 0", 120, "0 2.2", 0.03), ("ankle_pitch", "0 1 0", 70, "-1.0 0.8", 0.02), ("ankle_roll", "1 0 0", 40, "-0.5 0.5", 0.02)]
STAND = [0.0, -KNEE / 2, KNEE, -KNEE / 2, 0.0]


def joint(side, k):
    name, axis, _, limits, armature = JOINTS[k]
    return f'<joint name="{side}_{name}" type="hinge" axis="{axis}" range="{limits}" armature="{armature}" damping="0.4" frictionloss="0.3"/>'


def leg(side, sign):
    colour = "accent" if side == "left" else "light"
    return f"""
      <body name="{side}_hip" pos="0 {sign * HIP} 0">
        {joint(side, 0)}
        <inertial pos="0 0 0" mass="0.01" diaginertia="1e-4 1e-4 1e-4"/>
        <geom type="sphere" size="0.052" material="dark" class="shell"/>
        <body name="{side}_thigh">
          {joint(side, 1)}
          <inertial pos="0 0 {-THIGH / 2}" mass="{M_THIGH}" diaginertia="0.035 0.035 0.005"/>
          <geom type="capsule" fromto="0 0 -0.05 0 0 {-THIGH + 0.05}" size="0.048" material="{colour}" class="shell"/>
          <body name="{side}_shank" pos="0 0 {-THIGH}">
            {joint(side, 2)}
            <inertial pos="0 0 {-SHANK / 2}" mass="{M_SHANK}" diaginertia="0.026 0.026 0.003"/>
            <geom type="cylinder" size="0.048 0.05" euler="1.5708 0 0" material="dark" class="shell"/>
            <geom type="capsule" fromto="0 0 -0.05 0 0 {-SHANK + 0.05}" size="0.038" material="{colour}" class="shell"/>
            <body name="{side}_ankle" pos="0 0 {-SHANK}">
              {joint(side, 3)}
              <inertial pos="0 0 0" mass="0.01" diaginertia="1e-4 1e-4 1e-4"/>
              <geom type="sphere" size="0.040" material="dark" class="shell"/>
              <body name="{side}_foot">
                {joint(side, 4)}
                <inertial pos="{FOOT_X} 0 {-ANKLE / 2}" mass="{M_FOOT}" diaginertia="0.001 0.004 0.004"/>
                <geom name="{side}_sole" type="box" size="{FOOT[0]} {FOOT[1]} 0.015" pos="{FOOT_X} 0 {-ANKLE + 0.015}" material="dark" class="sole"/>
              </body>
            </body>
          </body>
        </body>
      </body>"""


def main():
    motors = "\n    ".join(f'<motor name="{s}_{n}" joint="{s}_{n}" ctrllimited="true" ctrlrange="-{limit} {limit}"/>'
                           for s in ("left", "right") for n, _, limit, _, _ in JOINTS)
    (HERE / "biped.xml").write_text(f"""<mujoco model="biped with ten joints">
  <!-- Own design, written by models/make_biped.py. -->
  <compiler angle="radian"/>
  <option timestep="0.001" integrator="implicitfast" cone="elliptic" impratio="10"/>
  <visual>
    <global offwidth="1280" offheight="960"/>
    <quality offsamples="8" shadowsize="4096"/>
    <map znear="0.02"/>
  </visual>
  <default>
    <default class="shell"><geom contype="0" conaffinity="0" mass="0"/></default>
    <default class="sole"><geom contype="1" conaffinity="2" friction="0.8" condim="4" mass="0"/></default>
    <default class="body"><geom contype="1" conaffinity="2" mass="0"/></default>
  </default>
  <asset>
    <texture name="sky" type="skybox" builtin="gradient" rgb1="0.86 0.89 0.92" rgb2="0.97 0.98 0.99" width="64" height="64"/>
    <texture name="floor" type="2d" builtin="checker" rgb1="0.80 0.83 0.86" rgb2="0.76 0.79 0.83" width="256" height="256"/>
    <material name="floor" texture="floor" texrepeat="12 12"/>
    <material name="dark" rgba="0.13 0.16 0.20 1"/>
    <material name="light" rgba="0.90 0.91 0.92 1"/>
    <material name="accent" rgba="0.92 0.47 0.12 1"/>
  </asset>
  <worldbody>
    <light pos="1 -2 4" dir="-0.25 0.5 -1" directional="true"/>
    <geom name="ground" type="plane" size="6 6 0.1" material="floor" contype="2" conaffinity="1"/>
    <body name="trunk" pos="0 0 1">
      <freejoint name="root"/>
      <inertial pos="0 0 {TRUNK_COM}" mass="{TRUNK}" diaginertia="0.30 0.24 0.14"/>
      <geom type="box" size="0.07 0.10 0.045" pos="0 0 0.02" material="dark" class="body"/>
      <geom name="chest" type="box" size="0.085 0.135 0.14" pos="0 0 0.24" material="light" class="body"/>
      <geom type="box" size="0.004 0.075 0.05" pos="0.086 0 0.27" material="accent" class="shell"/>
      <geom type="cylinder" size="0.03 0.04" pos="0.005 0 0.40" material="dark" class="shell"/>
      <geom name="head" type="ellipsoid" size="0.075 0.07 0.085" pos="0.01 0 0.48" material="dark" class="body"/>
      <body name="payload" pos="0.12 0 0.24">
        <inertial pos="0 0 0" mass="1e-6" diaginertia="1e-9 1e-9 1e-9"/>
      </body>{leg("left", 1)}{leg("right", -1)}
    </body>
  </worldbody>
  <actuator>
    {motors}
  </actuator>
</mujoco>
""")
    numbers = lambda values: ", ".join(str(float(v)) for v in values)  # noqa: E731
    (HERE.parent / "control-cpp/include/rb/biped_model.hpp").write_text(f"""// Written by models/make_biped.py. Nominal data; the simulated robot differs a little.
#pragma once

namespace rb::biped {{
constexpr double kHip = {HIP}, kThigh = {THIGH}, kShank = {SHANK}, kAnkle = {ANKLE};  // m
constexpr double kFootLength = {FOOT[0]}, kFootWidth = {FOOT[1]}, kFootForward = {FOOT_X};  // half sizes and offset, m
constexpr double kTrunk = {TRUNK}, kTrunkCom = {TRUNK_COM}, kThighMass = {M_THIGH}, kShankMass = {M_SHANK}, kFootMass = {M_FOOT};
constexpr double kStand[5] = {{{numbers(STAND)}}};
constexpr double kLimit[5] = {{{numbers(j[2] for j in JOINTS)}}};  // N m
}}  // namespace rb::biped
""")


if __name__ == "__main__":
    main()
