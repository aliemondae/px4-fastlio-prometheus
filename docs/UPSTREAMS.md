# Upstream provenance

| Component | Upstream URL | Local revision / state |
|---|---|---|
| FAST-LIO | https://github.com/hku-mars/FAST_LIO | `7cc4175de6f8ba2edf34bab02a42195b141027e9`, recovered by a complete Git-blob comparison of the metadata-less local tree after excluding generated data and identified project integration files. |
| ikd-Tree | https://github.com/hku-mars/ikd-Tree | Initialized recursively from the FAST-LIO commit's recorded Git submodule revision. |
| livox_ros_driver | https://github.com/Livox-SDK/livox_ros_driver | `v2.0.1` (`87ea65b394e1d75365f404a5bf2db8dce5e1e4b4`) is pinned by the build bootstrap as the compatible ROS build dependency. |
| Livox-SDK | https://github.com/Livox-SDK/Livox-SDK | `v2.3.0` (`7cf759a760ac674b7032c48b46ef8aaadab90383`) is pinned by the build bootstrap; the validated local SDK reports version 2.3.0. |
| MARSIM | https://github.com/hku-mars/MARSIM | Historical-only context. It is not required or provisioned by the Gazebo-only reproduction path. Its metadata-less local checkout revision remains unknown. |
| MAVROS | https://github.com/mavlink/mavros | Installed ROS package version `1.20.1-1focal.20250520.005419`; no local source checkout was copied. |
| PX4 Autopilot | https://github.com/PX4/PX4-Autopilot | `0bdf8c2fb015a536c8a36d3484aba46d733070bd`, described as `v1.18.0-beta1-457-g0bdf8c2fb0`. Local checkout had three unrelated untracked Xtensa toolchain archives; no tracked PX4 files were changed by this integration repository. |

The original local FAST-LIO workspace did not retain Git metadata. Its root
revision is nevertheless proven by matching every comparable upstream-tracked
file's Git blob ID against official history. Generated `Log/` and `PCD/`
content, the documented MARSIM configuration patch, and project-specific
Gazebo configuration/launch files were excluded; `ikd-Tree` is a Git submodule
entry in the upstream root tree. The bootstrap uses the recovered root SHA and
recursively initializes its recorded submodule rather than vendoring upstream
source.

The historical MARSIM patches remain context only. Validate their context
before use; they are not part of the supported Gazebo-only procedure.
