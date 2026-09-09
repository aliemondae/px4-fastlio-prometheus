# Excluded experiment artifacts

The following rosbag files remain outside Git at
`$FASTLIO_WS/artifacts/bags/`. They are evidence for the reported experiments,
not required runtime inputs, and are intentionally ignored by `.gitignore`.

| File | Size | Purpose | SHA-256 |
|---|---:|---|---|
| `pre_fix_sparse_divergence.bag` | 5,684,618 bytes | Sparse-scan / divergent FAST-LIO diagnostic | `12014dcb0649c5532002df7250794167643cb89a90a5f52bd5bcdeed400760fc` |
| `dense_stationary_fastlio.bag` | 273,349,730 bytes | 29.2-second stable stationary run | `d73d9d7331371fa9f79a180e8da052c976e2e9f666034a09ed89848c04e7c595` |
| `dense_motion_fastlio.bag` | 522,648,681 bytes | Bounded X/Y/Z FAST-LIO motion experiment | `5a036c6fcc44d7fcc36c1c8c1b2b7144182ba73cd93e23c6a9b712cda3fa9c0b` |

No rosbag, PCD, build output, container image, or generated simulator data is
part of this repository.
