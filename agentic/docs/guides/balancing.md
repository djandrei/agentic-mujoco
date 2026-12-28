# Balancing

How to keep something upright that falls over by itself: a pendulum on a cart, or a robot on two wheels.

1. Build the robot in the pose in which it should balance, as its initial pose or as a keyframe. Its centre of mass
   must be above the wheels. `check_stability` shows where it is.
2. Give the wheels motors, not position servos: balancing needs force.
3. `controller_balance` computes a controller for this pose and `savePath` keeps it. It fails, with the reason, when
   the motors cannot do it.
4. `sim_run` with `controllersFile`, starting tilted by a few degrees, then with `pushes`.

```xml
<mujoco model="balancer">
  <compiler angle="radian"/>
  <option timestep="0.002" integrator="implicitfast"/>
  <worldbody>
    <light pos="0 0 3"/>
    <geom name="floor" type="plane" size="5 5 0.1"/>
    <body name="chassis" pos="0 0 0.05">
      <freejoint name="root"/>
      <geom name="column" type="box" size="0.02 0.06 0.1" pos="0 0 0.11" mass="0.8"/>
      <body name="left" pos="0 0.08 0">
        <joint name="left" axis="0 1 0" damping="0.001" armature="0.0005"/>
        <geom name="left" type="cylinder" size="0.05 0.01" euler="1.5708 0 0" mass="0.05" friction="1"/>
      </body>
      <body name="right" pos="0 -0.08 0">
        <joint name="right" axis="0 1 0" damping="0.001" armature="0.0005"/>
        <geom name="right" type="cylinder" size="0.05 0.01" euler="1.5708 0 0" mass="0.05" friction="1"/>
      </body>
    </body>
  </worldbody>
  <actuator>
    <motor name="left" joint="left" gear="0.5" ctrlrange="-1 1"/>
    <motor name="right" joint="right" gear="0.5" ctrlrange="-1 1"/>
  </actuator>
</mujoco>
```

## When it does not work

- It falls at once from a larger tilt: the motors are too weak or the wheels slip. Look at `actuator:left.force` and
  the speed of the wheels in `sim_plot`. A lower centre of mass or stronger motors help.
- It trembles: lower `stiffness` in `controller_balance`.
- The controller knows every position and speed exactly and at once. A real robot has a gyroscope with noise and a
  delay, so leave room: it should also survive pushes well above what you expect.
