# SW2URDF Export Report

Status: WARN
Generated: 2026-12-16 15:36:20 -05:00
Plugin version: 1.6
Commit version: 5d5a4c6b856f
Commit hash: 5d5a4c6b856f
Build version: 1.6.0.0
Build time UTC: 2026-12-11T07:34:38Z
Dirty state: false
Robot name: kinexeno
ROS package: kinexeno
Selected targets: MuJoCo MJCF
Unselected target directories: retained and not validated by this export
Export meshes: true
Mesh format: STL
Export parameters: export_meshes=true, mesh_format=STL, inertial_validation_rows=105, mesh_manifest_rows=0, requested_collision_strategies=none, effective_collision_strategies=none, collision_urdf_refs=none, stl_reduction_ratios=none, stl_quality_settings=none
Elapsed: 00:36

## Health Summary

| Check | Status | Detail |
| --- | --- | --- |
| Overall | WARN | failures=0, warnings=1 |
| ROS package completeness | SKIP | critical_missing=0, optional_missing=0 |
| ROS package parity | SKIP | critical_mismatches=0, optional_mismatches=0 |
| Inertial validation | PASS | rows=105, failures=0, warnings=0 |
| Mesh manifest paths | WARN | rows=0, missing_visual=0, missing_collision=0 |
| Collision strategy | PASS | fallbacks=0, requested=none, effective=none, urdf_refs=none |
| STL reduction | WARN | stats_rows=0, high_estimate_errors=0, reduction_warnings=0, ratios=none |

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
| mesh_manifest_rows | 0 |
| requested_collision_strategies | none |
| effective_collision_strategies | none |
| collision_urdf_refs | none |
| stl_reduction_ratios | none |
| stl_quality_settings | none |

## Package Files

| Item | Status | Required | Path |
| --- | --- | --- | --- |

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

- Mesh manifest rows: 0
- Visual meshes present: 0/0
- Collision meshes present: 0/0
- Visual mesh bytes: 0
- Collision mesh bytes: 0
- Visual STL triangles: 0
- Collision STL triangles: 0
- Average collision mesh byte reduction vs visual: none
- Average collision mesh triangle reduction vs visual: none
- Requested STL reduction ratios: none
- STL quality settings: none
- Average actual STL reduction: none
- Requested collision strategies: none
- Effective collision strategies: none
- Collision URDF refs: none
- Collision strategy fallbacks: 0
- CSV: config/mesh_manifest.csv

## STL Reduction Details

| Link | Quality | Target removal ratio | Original bytes | Original triangles | Target triangles | Final bytes | Final triangles | Actual reduction | Result | Notes |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| none | | | | | | | | none | | |

## Collision Strategies

| Link | Requested | Effective | Geometry | URDF collision ref | Notes | Collision artifact exists | Collision artifact bytes | Collision artifact triangles | Byte reduction vs visual | Triangle reduction vs visual | Collision artifact URI |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| none | none | none | none | none | none | false |  |  | none | none |  |

## Findings

- WARN: No mesh manifest rows were produced.


Native geometry and relative asset references were validated by this target's exporter. See export_report.json for its format-specific validation results.
