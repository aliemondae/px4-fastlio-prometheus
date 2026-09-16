# Upstream versions

| Component | Source | Version used |
|---|---|---|
| FAST-LIO | [hku-mars/FAST_LIO](https://github.com/hku-mars/FAST_LIO) | `7cc4175de6f8ba2edf34bab02a42195b141027e9` |
| ikd-Tree | [hku-mars/ikd-Tree](https://github.com/hku-mars/ikd-Tree) | Recorded FAST-LIO submodule revision |
| livox_ros_driver | [Livox-SDK/livox_ros_driver](https://github.com/Livox-SDK/livox_ros_driver) | v2.0.1, `87ea65b394e1d75365f404a5bf2db8dce5e1e4b4` |
| Livox-SDK | [Livox-SDK/Livox-SDK](https://github.com/Livox-SDK/Livox-SDK) | v2.3.0, `7cf759a760ac674b7032c48b46ef8aaadab90383` |
| MAVROS | [mavlink/mavros](https://github.com/mavlink/mavros) | ROS package `1.20.1-1focal.20250520.005419` |
| PX4 Autopilot | [PX4/PX4-Autopilot](https://github.com/PX4/PX4-Autopilot) | `0bdf8c2fb015a536c8a36d3484aba46d733070bd` (`v1.18.0-beta1-457-g0bdf8c2fb0`) |
| Prometheus | Upstream checkout supplied through `PROMETHEUS_SOURCE_ROOT` | `5dcd8cfa764d558f3e15dcb88aa7d49e32c54cce` |

The bootstrap scripts clone the listed FAST-LIO and Livox revisions; upstream
source trees are not vendored here.
