# A first robot

How to build a robot with these tools, from an empty project to one that moves.

1. `project_open` a folder. Its main model is `main.xml`.
2. Write the model with `file_write`, then `model_check` it. Fix what it reports and look at its warnings.
3. Look at it with `view_capture`, also with `frames` and `labels` switched on in `view_options`.
4. `sim_run` it, and read the results with `sim_plot`, `sim_data` and `view_sequence`.
5. Check the design: `check_torque`, `check_reach`, `check_clearance`, `check_stability`.
6. Change numbers with `model_set`, which leaves the rest of the file as it is, and run again.

## The model

Everything is in metres, kilograms, seconds and newtons. **Orientations and joint ranges in the file are in
degrees** unless the compiler element says `angle="radian"`. Keyframes and actuator ranges are always in radians,
and so is everything that the tools take and give.

A body is one rigid part. A joint inside a body lets that body move against the one around it; without a
joint the two are fixed to each other. Geoms give a body its shape and mass, sites mark points on it.

```xml
<mujoco model="arm">
  <compiler angle="radian"/>
  <worldbody>
    <light pos="0 -1 2" dir="0 0.5 -1"/>
    <geom name="floor" type="plane" size="1 1 0.1"/>
    <body name="base" pos="0 0 0.05">
      <geom name="base" type="cylinder" size="0.06 0.05" mass="1"/>
      <body name="upper" pos="0 0 0.08">
        <joint name="shoulder" axis="0 -1 0" range="-0.3 1.5" damping="0.5" armature="0.01"/>
        <geom name="upper" type="capsule" fromto="0.03 0 0 0.25 0 0" size="0.02" mass="0.3"/>
        <body name="lower" pos="0.28 0 0">
          <joint name="elbow" axis="0 -1 0" range="-2 2" damping="0.2" armature="0.005"/>
          <geom name="lower" type="capsule" fromto="0.03 0 0 0.2 0 0" size="0.015" mass="0.15"/>
          <site name="tip" pos="0.215 0 0"/>
        </body>
      </body>
    </body>
  </worldbody>
  <actuator>
    <motor name="shoulder" joint="shoulder" gear="5" ctrlrange="-1 1"/>
    <motor name="elbow" joint="elbow" gear="2" ctrlrange="-1 1"/>
  </actuator>
</mujoco>
```

## Making it move

A motor only pushes. To bring a joint to an angle, give `sim_run` a position controller for each joint, with
`gravityCompensation` so that it does not sag:

    controllers: [{type: "position", joint: "shoulder", target: 0.8, gravityCompensation: true},
                  {type: "position", joint: "elbow", target: -0.5, gravityCompensation: true}]

A robot that moves about needs a `<freejoint/>` in its outermost body. Without one it is bolted to the world.

## What to give every design

- Limits on every joint (`range`), and some `damping`.
- A mass or density for every geom that you know. The default density is that of water, 1000 kg/m^3.
- Names for everything that you want to measure or change later.
- A starting pose without overlaps; `model_check` warns about them. Leave a gap of a few millimetres.
