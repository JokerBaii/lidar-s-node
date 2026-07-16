# 源码布局

This workspace keeps first-party code grouped by runtime responsibility:

- `interfaces`: shared ROS messages and services only. Do not put runtime nodes here.
- `sensors`: optional local sensor input packages, currently depth-camera acquisition and conversion.
- `mapping`: the local mapping pipeline, including LiDAR preprocessing, fusion, reconstruction, export, and launch entry points.
- `third_party`: vendored runtime dependencies. Keep vendor source isolated from first-party MIT packages.

The canonical runtime chain is:

`FAST-LIVO2 /cloud_registered -> fast_livo_bridge_node -> cloud_fusion_node -> /model/cloud -> system_manager_node`

Depth-camera packages are local optional inputs. They should publish into the mapping pipeline without introducing a second protocol or transport layer.

Inside `mapping_runtime_pkg`, runtime code is grouped by module instead of flat source lists:

- `src/lidar`: FAST-LIVO2 bridge and preprocessing
- `src/fusion`: synchronization, transforms, fusion, boundary-witness runtime
- `src/reconstruction`: incremental reconstruction, mesh export, system manager
- `src/boundary_witness`: boundary-witness geometry helpers
