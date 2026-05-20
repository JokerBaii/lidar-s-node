# Source Layout

This workspace keeps first-party code grouped by runtime responsibility:

- `interfaces`: shared ROS messages and services only. Do not put runtime nodes here.
- `sensors`: optional local sensor input packages, currently depth-camera acquisition and conversion.
- `mapping`: the local mapping pipeline, including LiDAR preprocessing, fusion, bringup, and runtime gates.
- `bridge`: outbound protocol adapters for the modeling endpoint.
- `third_party`: vendored runtime dependencies. Keep vendor source isolated from first-party MIT packages.

The canonical runtime chain is:

`FAST-LIVO2 /cloud_registered -> fast_livo_bridge_node -> cloud_fusion_node -> /model/cloud -> model_bridge_node`

Depth-camera packages are local optional inputs. They should publish into the mapping pipeline without changing the modeling endpoint contract.
