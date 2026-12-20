# Third-party components and licensing

## Project license

Original RC_lixvo source, configuration, tests and documentation are released under the [BSD-3-Clause License](LICENSE). The root license does not replace a license belonging to a vendored or adapted third-party component.

This repository is a mixed-license distribution. Check this file and the files in `LICENSES/` before redistributing a binary, publishing a fork, or using the project commercially.

## Components

| Component | Location | Version or source | License | Default build |
| --- | --- | --- | --- | --- |
| FAST-LIO2 | `third_party/FAST_LIO` | `hku-mars/FAST_LIO` commit `cc3c9e8b1469b33b8072764d6db2348ed6dc597f` | GPL-2.0-only | Separate frontend build |
| ikd-Tree | `third_party/FAST_LIO/include/ikd-Tree` | `hku-mars/ikd-Tree` commit `e2e3f4e9d3b95a9e66b1ba83dc98d4a05ed8a3c4` | GPL-2.0-only as distributed with FAST-LIO2 | Separate frontend build |
| Livox message definitions | `third_party/livox_interfaces` | `Livox-SDK/livox_ros_driver2` commit `21445540f0d100dc86a7e6df312dd70bbdb4afdf` | MIT | Optional frontend build |
| BTC descriptor | `third_party/btc_descriptor` | `hku-mars/btc_descriptor` commit `742af157036144edad9a8350330c0158ea1a40d5` | **No upstream license identified** | Enabled in the navigation default |
| Scan Context++ | `third_party/scancontext_tro`, `src/scan_context.cpp` and related API | `gisbi-kim/scancontext_tro` commit `b463bb7159a883ae8c36b5825547299c5bbded26` | CC BY-NC-SA 4.0 | Enabled in the navigation default |
| RC 2027 simulation field | `handoff/assets/rc2027_field` | Local simulation asset | MIT, with separate competition-rights notice | Included |
| Livox scan simulation table | `handoff/assets/catkin_ws/src/livox_laser_simulation` | Local simulation asset | MIT | Included |

The exact third-party texts are copied to `LICENSES/` where redistribution permits it. Upstream copyright and attribution notices remain in the vendored directories.

## BTC status

The pinned BTC package has `<license>TODO</license>` and no license file in the pinned tree. The repository therefore does not grant a new license for BTC. Do not redistribute the BTC source or a binary containing it for a new purpose without written permission from the copyright holders. The navigation default builds BTC because it is part of the tested pipeline. Review and document the permission you have before redistribution.

## Scan Context++ status

The C++ implementation in `src/scan_context.cpp` is an adaptation of the upstream T-RO implementation. The upstream README states CC BY-NC-SA 4.0. It requires attribution, prohibits commercial use, and requires ShareAlike for adaptations. The navigation default builds this implementation as part of the tested pipeline.

## Build modes

The navigation default build compiles BTC and Scan Context++ so it matches the tested pipeline:

```sh
cmake -S . -B build-restricted -DWITH_RESTRICTED_DESCRIPTORS=ON
cmake --build build-restricted -j4
```

The legacy-only build is an explicit alternative:

```sh
cmake -S . -B build-legacy -DWITH_RESTRICTED_DESCRIPTORS=OFF
cmake --build build-legacy -j4
```

`WITH_RESTRICTED_DESCRIPTORS=ON` does not relicense BTC or Scan Context++ under BSD. It selects the upstream components for compilation while their original terms remain applicable.

## Notices for downstream distributions

A distribution that includes the ROS 2 FAST-LIO2 frontend must comply with GPL-2.0-only and preserve the upstream notices. A distribution that includes Scan Context++ must comply with CC BY-NC-SA 4.0. BTC remains pending permission. System packages such as ROS 2, GTSAM, PCL, Eigen, TBB and Boost are not relicensed by this repository and retain their own licenses.
