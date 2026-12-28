# Bringing in CAD parts

How to use a part drawn in FreeCAD, OpenSCAD or another CAD program.

1. Export the part as STL (binary) or OBJ, one file for each rigid part, and put it into the project.
2. `mesh_info` with its `path` measures it, says whether the surface is closed, and guesses the unit. CAD programs
   export millimetres; MuJoCo works in metres. Then it takes `scale="0.001 0.001 0.001"`.
3. Add it as an asset and use it in a geom.

```xml
<mujoco>
  <asset>
    <mesh name="bracket" file="bracket.stl" scale="0.001 0.001 0.001" inertia="exact"/>
  </asset>
  <worldbody>
    <light pos="0 0 2"/>
    <body name="bracket" pos="0 0 0.2">
      <freejoint/>
      <geom name="bracket" type="mesh" mesh="bracket" density="1240" rgba="0.8 0.8 0.9 1"/>
    </body>
  </worldbody>
</mujoco>
```

## Mass

MuJoCo computes mass from volume and `density`: 1240 for PLA, 1040 for ABS, 2700 for aluminium, 7850 for steel, in
kg/m^3. A printed part is not solid; weigh it, or slice it, and give `mass` instead. Use `inertia="exact"`: the
default overestimates parts with holes or hollows. If the surface is not closed, repair it in the CAD program.

## Position

MuJoCo moves a mesh so that its centre of mass is at the geom's position, and turns it to its main axes. It undoes
this when it places the geom, so **the part appears where the CAD program had its origin**, and `pos` of the geom
moves it from there. Put the origin in the CAD program at the point where the part is mounted.

## Collisions

A mesh collides as its convex hull: holes and notches are filled. `mesh_info` says by how much that differs. Where
it matters, show the mesh without collisions and put simple shapes in its place:

```xml
<mujoco>
  <asset><mesh name="bracket" file="bracket.stl" scale="0.001 0.001 0.001" inertia="exact"/></asset>
  <worldbody>
    <body name="bracket" pos="0 0 0.2">
      <geom name="looks" type="mesh" mesh="bracket" contype="0" conaffinity="0" density="1240"/>
      <geom name="plate" type="box" size="0.02 0.02 0.002" mass="0" group="3"/>
    </body>
  </worldbody>
</mujoco>
```

## Robots in URDF

`urdf_import` makes an MJCF file from a URDF file, and says what it left out. Add motors, limits and damping
yourself: URDF has no motors.
