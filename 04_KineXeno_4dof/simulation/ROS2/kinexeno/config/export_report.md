# SW2URDF Export Report

Status: PASS
Generated: 2026-12-16 15:36:08 -05:00
Plugin version: 1.6
Commit version: 5d5a4c6b856f
Commit hash: 5d5a4c6b856f
Build version: 1.6.0.0
Build time UTC: 2026-12-11T07:34:38Z
Dirty state: false
Robot name: kinexeno
ROS package: kinexeno
Selected targets: ROS 2
Unselected target directories: retained and not validated by this export
Export meshes: true
Mesh format: STL
Export parameters: export_meshes=true, mesh_format=STL, inertial_validation_rows=105, mesh_manifest_rows=5, requested_collision_strategies=BoxPrimitive=1, ConvexHull=3, VisualMesh=1, effective_collision_strategies=BoxPrimitive=1, ConvexHull=3, VisualMesh=1, collision_urdf_refs=mesh=4, native:box=1, stl_reduction_ratios=0=5, stl_quality_settings=fine=5
Elapsed: 00:23

## Health Summary

| Check | Status | Detail |
| --- | --- | --- |
| Overall | PASS | failures=0, warnings=0 |
| ROS 2 URDF | PASS | links=5, joints=4, mesh_refs=9, missing_mesh_refs=0, duplicate_links=0, duplicate_joints=0 |
| ROS package completeness | PASS | critical_missing=0, optional_missing=0 |
| ROS package parity | SKIP | critical_mismatches=0, optional_mismatches=0 |
| Inertial validation | PASS | rows=105, failures=0, warnings=0 |
| Mesh manifest paths | PASS | rows=5, missing_visual=0, missing_collision=0 |
| Collision strategy | PASS | fallbacks=0, requested=BoxPrimitive=1, ConvexHull=3, VisualMesh=1, effective=BoxPrimitive=1, ConvexHull=3, VisualMesh=1, urdf_refs=mesh=4, native:box=1 |
| STL reduction | PASS | stats_rows=5, high_estimate_errors=0, reduction_warnings=0, ratios=0=5 |

## Export Parameters

| Parameter | Value |
| --- | --- |
| output_root | D:\temp\versitle_robot_arm\Dynamic\ |
| robot_name | kinexeno |
| ros1_package_name | kinexeno |
| ros2_package_name | kinexeno |
| ros1_package_directory | D:\temp\versitle_robot_arm\Dynamic\ROS1\kinexeno\ |
| ros2_package_directory | D:\temp\versitle_robot_arm\Dynamic\ROS2\kinexeno\ |
| ros1_urdf | D:\temp\versitle_robot_arm\Dynamic\ROS1\kinexeno\urdf\kinexeno.urdf |
| ros2_urdf | D:\temp\versitle_robot_arm\Dynamic\ROS2\kinexeno\urdf\kinexeno.urdf |
| export_meshes | true |
| mesh_format | STL |
| inertial_validation_rows | 105 |
| mesh_manifest_rows | 5 |
| requested_collision_strategies | BoxPrimitive=1, ConvexHull=3, VisualMesh=1 |
| effective_collision_strategies | BoxPrimitive=1, ConvexHull=3, VisualMesh=1 |
| collision_urdf_refs | mesh=4, native:box=1 |
| stl_reduction_ratios | 0=5 |
| stl_quality_settings | fine=5 |

## ROS 2 URDF

- File: D:\temp\versitle_robot_arm\Dynamic\ROS2\kinexeno\urdf\kinexeno.urdf
- Exists: true
- XML parse: OK
- Root is robot: true
- Robot name: kinexeno
- Links: 5
- Joints: 4
- Duplicate link names: none
- Duplicate joint names: none
- Mesh references: 9
- Missing mesh references: 0

## Package Files

| Item | Status | Required | Path |
| --- | --- | --- | --- |
| ROS 2 package directory | OK | yes | D:\temp\versitle_robot_arm\Dynamic\ROS2\kinexeno\ |
| ROS 2 package.xml | OK | yes | D:\temp\versitle_robot_arm\Dynamic\ROS2\kinexeno\package.xml |
| ROS 2 CMakeLists.txt | OK | yes | D:\temp\versitle_robot_arm\Dynamic\ROS2\kinexeno\CMakeLists.txt |
| ROS 2 URDF | OK | yes | D:\temp\versitle_robot_arm\Dynamic\ROS2\kinexeno\urdf\kinexeno.urdf |
| ROS 2 config directory | OK | yes | D:\temp\versitle_robot_arm\Dynamic\ROS2\kinexeno\config\ |
| ROS 2 display.launch.py | OK | yes | D:\temp\versitle_robot_arm\Dynamic\ROS2\kinexeno\launch\display.launch.py |
| ROS 2 gazebo.launch.py | OK | yes | D:\temp\versitle_robot_arm\Dynamic\ROS2\kinexeno\launch\gazebo.launch.py |
| ROS 2 meshes directory | OK | yes | D:\temp\versitle_robot_arm\Dynamic\ROS2\kinexeno\meshes\ |
| ROS 2 visual meshes directory | OK | yes | D:\temp\versitle_robot_arm\Dynamic\ROS2\kinexeno\meshes\visual |
| ROS 2 visual mesh files | OK | yes | D:\temp\versitle_robot_arm\Dynamic\ROS2\kinexeno\meshes\visual |
| ROS 2 collision meshes directory | OK | yes | D:\temp\versitle_robot_arm\Dynamic\ROS2\kinexeno\meshes\collision |
| ROS 2 collision mesh files | OK | yes | D:\temp\versitle_robot_arm\Dynamic\ROS2\kinexeno\meshes\collision |
| ROS 2 inertial validation CSV | OK | yes | D:\temp\versitle_robot_arm\Dynamic\ROS2\kinexeno\config\inertial_validation.csv |
| ROS 2 mesh manifest CSV | OK | yes | D:\temp\versitle_robot_arm\Dynamic\ROS2\kinexeno\config\mesh_manifest.csv |

## ROS Package Parity

- Parity rows: 0
- Parity mismatches: 0

| Category | Relative path | ROS 1 | ROS 2 | Required |
| --- | --- | --- | --- | --- |

## Inertial Validation

- Inertial validation rows: 105
- Failed rows: 0
- Warning rows: 0
- Physical inertia failures: 0
- Magnitude warnings: 0
- Inertia display warnings: 0
- Display blocked by invalid physics: 0
- Display failed after valid physics: 0
- Failed links: none
- Warning links: none
- Magnitude warning links: none
- Display failure links: none
- CSV: config/inertial_validation.csv

### Inertial Link Summary

| Link | Coordinate system | Status | Rows | Numeric | Physical failures | Magnitude warnings | Display warnings | Max abs error | Max relative error | Failed quantities | Warning quantities |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| base_link | Origin_global | PASS | 21 | 10 | 0 | 0 | 0 | 0 | 0% | none | none |
| elbow_link | Origin_J3 | PASS | 21 | 10 | 0 | 0 | 0 | 0 | 0% | none | none |
| shoulder_link | Origin_J2 | PASS | 21 | 10 | 0 | 0 | 0 | 0 | 0% | none | none |
| waist_link | Origin_J1 | PASS | 21 | 10 | 0 | 0 | 0 | 0 | 0% | none | none |
| wrist_gripper_link | Origin_J4 | PASS | 21 | 10 | 0 | 0 | 0 | 0 | 0% | none | none |

## Mesh Manifest

- Mesh manifest rows: 5
- Visual meshes present: 5/5
- Collision meshes present: 4/5
- Visual mesh bytes: 155526920
- Collision mesh bytes: 29505036
- Visual STL triangles: 3110530
- Collision STL triangles: 590106
- Original visual STL triangles: 3110530
- Original visual STL bytes: 155526920
- Target ratios describe triangles to remove; actual results are measured from exported STL files.
- Average collision mesh byte reduction vs visual: 74.99%
- Average collision mesh triangle reduction vs visual: 79.99%
- Requested STL reduction ratios: 0=5
- STL quality settings: fine=5
- Average actual STL reduction: 0%
- Requested collision strategies: BoxPrimitive=1, ConvexHull=3, VisualMesh=1
- Effective collision strategies: BoxPrimitive=1, ConvexHull=3, VisualMesh=1
- Collision URDF refs: mesh=4, native:box=1
- Collision strategy fallbacks: 0
- CSV: config/mesh_manifest.csv

## STL Reduction Details

| Link | Quality | Target removal ratio | Original bytes | Original triangles | Target triangles | Final bytes | Final triangles | Actual reduction | Result | Notes |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| base_link | fine | 0 | 38432984 | 768658 | 768658 | 38432984 | 768658 | 0% | unchanged |  |
| waist_link | fine | 0 | 37329984 | 746598 | 746598 | 37329984 | 746598 | 0% | unchanged |  |
| shoulder_link | fine | 0 | 34857684 | 697152 | 697152 | 34857684 | 697152 | 0% | unchanged |  |
| elbow_link | fine | 0 | 15407784 | 308154 | 308154 | 15407784 | 308154 | 0% | unchanged |  |
| wrist_gripper_link | fine | 0 | 29498484 | 589968 | 589968 | 29498484 | 589968 | 0% | unchanged |  |

## Collision Strategies

| Link | Requested | Effective | Geometry | URDF collision ref | Notes | Collision artifact exists | Collision artifact bytes | Collision artifact triangles | Byte reduction vs visual | Triangle reduction vs visual | Collision artifact URI |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| base_link | BoxPrimitive | BoxPrimitive | urdf_box_primitive | native:box | ok | false |  | 12 | none | 100% |  |
| waist_link | ConvexHull | ConvexHull | convex_hull | package://kinexeno/meshes/collision/waist_link.STL | ok | true | 2284 | 44 | 99.99% | 99.99% | package://kinexeno/meshes/collision/waist_link.STL |
| shoulder_link | ConvexHull | ConvexHull | convex_hull | package://kinexeno/meshes/collision/shoulder_link.STL | ok | true | 1984 | 38 | 99.99% | 99.99% | package://kinexeno/meshes/collision/shoulder_link.STL |
| elbow_link | ConvexHull | ConvexHull | convex_hull | package://kinexeno/meshes/collision/elbow_link.STL | ok | true | 2284 | 44 | 99.99% | 99.99% | package://kinexeno/meshes/collision/elbow_link.STL |
| wrist_gripper_link | VisualMesh | VisualMesh | visual_mesh_copy | package://kinexeno/meshes/collision/wrist_gripper_link.STL | ok | true | 29498484 | 589968 | 0% | 0% | package://kinexeno/meshes/collision/wrist_gripper_link.STL |

## Findings

- None

