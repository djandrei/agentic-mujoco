# Fixing instability

What to do when `sim_run` says that the simulation became unstable, or when parts shake, sink in or fly apart.

Look first: `view_sequence` just before it happened, and `sim_plot` of the joint that `sim_run` names. Then go
through the causes, the most frequent ones first.

1. **Parts overlap at the start.** They are pushed apart violently in the first milliseconds. `model_check` warns
   about it. Move them apart, or exclude the pair with `<exclude>` in `<contact>` if they belong together.
2. **The time step is too large.** Try `timestepS: 0.001` in `sim_run`, or half of that. If this helps, keep it in
   `<option timestep="0.001"/>`. The default is 0.002. Stiff servos and light parts need smaller steps.
3. **A gain is too high.** Lower `kp` of a servo, or the gains of a controller. Give a servo `dampratio="1"`.
4. **A light part on a strong motor.** Give the joint `armature`, the inertia of the motor behind its gearbox, for
   example 0.01 for a joint of a small robot. This is real, and helps more than anything else.
5. **Very different masses in contact**, such as a gram under a kilogram. Make them more alike.
6. **Damping that is too strong for the integrator.** Use `<option integrator="implicitfast"/>`, which is also a
   good choice in general.
7. **Wrong units.** A mesh in millimetres is a thousand times too large, and its mass a thousand million times.
   `mesh_info` tells.

```xml
<mujoco>
  <compiler angle="radian"/>
  <option timestep="0.001" integrator="implicitfast"/>
  <default>
    <joint armature="0.01" damping="0.1"/>
    <position kp="20" dampratio="1" forcerange="-5 5"/>
  </default>
  <worldbody>
    <body name="a" pos="0 0 0.5">
      <joint name="one" axis="0 1 0" range="-1.5 1.5"/>
      <geom name="a" type="capsule" fromto="0 0 0 0.2 0 0" size="0.02"/>
      <body name="b" pos="0.2 0 0">
        <joint name="two" axis="0 1 0" range="-2 2"/>
        <geom name="b" type="capsule" fromto="0 0 0 0.2 0 0" size="0.02"/>
      </body>
    </body>
  </worldbody>
  <contact><exclude body1="world" body2="b"/></contact>
  <actuator><position name="one" joint="one"/><position name="two" joint="two"/></actuator>
</mujoco>
```

## Contacts that slip or sink in

- An object slides out of a gripper: raise `friction` of the pads (the larger of the two geoms counts), use
  `condim="4"` so that it also resists twisting, and `<option cone="elliptic" impratio="10"/>`, which stops slow
  creeping.
- Parts sink into each other: contacts are soft on purpose. `solref="0.004 1"` makes them harder; its first number
  must stay at least twice the time step.
