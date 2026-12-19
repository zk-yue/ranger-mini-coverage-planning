# AgileX Ranger Mini in Gazebo Fortress

The chassis, steering assemblies and wheels use the [AgileX Ranger Mini CAD export](https://github.com/agilexrobotics/ugv_gazebo_sim/tree/4b4c3114c168d574bccd37fd6b29d9127875e744/ranger/ranger_mini) from the `old_version` branch. This is the model included with the original project. Its nine binary STL files and `ranger_mini.urdf` match the upstream Git blobs at `4b4c3114c168d574bccd37fd6b29d9127875e744`. The [upstream manifest](https://github.com/agilexrobotics/ugv_gazebo_sim/blob/4b4c3114c168d574bccd37fd6b29d9127875e744/ranger/ranger_mini/package.xml) specifies BSD without a variant. The mesh geometry and CAD data retain their upstream terms. Confirm the applicable BSD terms before redistribution.

## ROS 2 adaptation

- The [Xacro](urdf/ranger.urdf.xacro) centers `base_link` on the floor halfway between the steering axes. The CAD chassis origin moves to (−0.084515, 0, 0.2168) m. The CAD steering and wheel frames map (x, y, z) to (y, x, −z) in the corresponding ROS frames. The model retains the exported masses and inertia tensors in their local orientations.
- The four steering axes lie at (±0.179145, ±0.180, 0.2725) m. Wheel axles sit 0.179 m below the pivots. The model centers each wheel under its pivot, omitting small asymmetric offsets of up to 1.3 mm in the export. Positive steering is about +Z. Positive wheel velocity is about +Y.
- The Gazebo controller uses a 0.35829 m wheelbase, 0.360 m steering track and 0.0935 m tire radius. Boxes and cylinders approximate collisions. The planar simulator keeps its own geometry.
- The project adds a central lidar at z = 0.438 m above the deck rails. The finishes, lidar, joint limits and control settings belong to this simulation. The CAD data alone does not establish real vehicle performance.

## Reproduce the mesh groups

The installed package includes all visual meshes. Launching requires no network access or ROS 1 packages. To rebuild the groups, run the following in the workspace root with NumPy available and the upstream repository checked out at the revision above.

```bash
python3 scripts/prepare_meshes.py /path/to/ugv_gazebo_sim/ranger/ranger_mini/meshes
colcon build --packages-select ranger_gazebo
```

The preparation script checks each input against the pinned Git blob IDs. It separates the body panels, grille, bumpers and rails by SolidWorks part boundaries, then groups each wheel into tire and hub surfaces by radius. The four steering meshes pass through unchanged. All 241,554 input triangles retain their original coordinates and normals.
