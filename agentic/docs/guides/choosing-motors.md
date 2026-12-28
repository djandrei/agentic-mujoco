# Choosing motors

How strong a motor has to be, and how to describe it.

## How much torque

1. Describe the masses well: they decide everything. Compare with `model_tree` and `export` of the masses.
2. `check_torque` with `anyPose: true` and the `payload` finds the worst pose of each joint and the torque
   that it takes. That is only for standing still.
3. `check_torque` with a `motion` adds what it takes to speed up and slow down, and gives the top speed and
   power, to compare with a data sheet.
4. Keep a margin. 1.3 is little; 2 is common, because friction, cables and voltage take their part.

Motors in this simulation give their full force at any speed. A real motor gives none at its no-load speed, so
compare `maxSpeedRadPerS` with the speed at which the motor still has the torque that you need.

## How to write it down

- `motor`: the control is the force. With `gear="G"` the joint gets G times the control. For a gearmotor with a
  stall torque of 3 N m write `gear="3" ctrlrange="-1 1"`, so that the control is a fraction of full power.
- `position`: a servo. `kp` is torque per angle, `dampratio="1"` makes it settle without swinging, and
  `forcerange` limits its torque. Without `forcerange` it is infinitely strong and `check_torque` cannot judge it.
- `armature` of the joint is the inertia of the motor's rotor, seen through the gearbox: J * N^2. Leaving it out
  makes a geared joint far too lively, and the simulation less stable.
- `damping` and `frictionloss` of the joint describe the gearbox.

```xml
<mujoco>
  <compiler angle="radian"/>
  <worldbody>
    <body name="link" pos="0 0 0.5">
      <!-- rotor of 1e-6 kg m^2 behind a 100:1 gearbox -->
      <joint name="hinge" axis="0 1 0" range="-1.5 1.5" armature="0.01" damping="0.05" frictionloss="0.03"/>
      <geom type="capsule" fromto="0 0 0 0.2 0 0" size="0.015" mass="0.2"/>
    </body>
    <body name="servo_link" pos="0 0.3 0.5">
      <joint name="servo_hinge" axis="0 1 0" range="-1.5 1.5" armature="0.005" damping="0.05"/>
      <geom type="capsule" fromto="0 0 0 0.2 0 0" size="0.015" mass="0.2"/>
    </body>
  </worldbody>
  <actuator>
    <motor name="gearmotor" joint="hinge" gear="3" ctrlrange="-1 1"/>
    <position name="servo" joint="servo_hinge" kp="15" dampratio="1" forcerange="-1.5 1.5" ctrlrange="-1.5 1.5"/>
  </actuator>
</mujoco>
```

## Which gear

A higher gear gives more torque and less speed, and its rotor inertia grows with the square. `design_sweep` can
try them: vary the motor's `gear` and the joint's `armature` with `combine: "together"`, and measure how far or
how fast the joint gets.
