# LibraryF cold10 reproduction

# Cold10 recorded-data results

Original upstream: DeepRoboticsLab/lightning-lm-deep-robotics commit 9eb9f9381ca5aea8d3d0008a3ca94e6265c9ecbf. BSD-3-Clause and existing upstream third-party notices retained. No organizer endorsement or award decision implied.

LibraryF: Ubuntu 22.04 x86_64, ROS 2 Humble, CMake Release, four distinct physical cores 12,14,16,18; recorded full bag at 1×, memory limit 4 GiB and swap limit zero. Source: sealed cold10 reports, 2026-12-30. Obtain the official recording and masks from the organizer; this package does not include them.

| LiDAR correction rate | Updates | Keyframes | Facade RMS angle | Weakest wall coverage | Return road height P90 | Final minute height P90 | Valid localization / requests | Exact same-time pairs / 3D difference P90 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| 5 Hz | 5547 | 693 | 0.236° | 80.14% | 2390 cells / 3.67 cm | 986 / 3.69 cm | 5065 / 5071 | 617 / 12.00 cm |
| 10 Hz | 11095 | 720 | 0.156° | 55.42% | 2433 cells / 3.79 cm | 1039 / 3.94 cm | 5273 / 5279 | 379 / 17.07 cm |

Both runs received 11,098 LiDAR scans and 213,167 IMU messages, drained sensor/loop queues, and preserved 17 native map outputs through independent reload. Height compares two visits to identical cells. Localization compares saved-map keyframes with independently initialized localization on the same recording, not external ground truth. At 10 Hz weakest wall coverage regressed; callback-to-publication P90/P99/max were 64.48/81.97/146.70 ms. 5/10 Hz recorded 10/19 callbacks over 100 ms. Online map corrections first reached 20.97/23.27 m, whereas adjacent raw odometry steps were 0.286/0.149 m. No fully disjoint matched last-minute keyframe pairs survived exclusions. Prefer the 5 Hz setting and report limitations.

Upstream default vs candidate configurations differ: gyr_cov 0.1 vs 0.0004; b_gyr_cov 0.0001 vs 1e-8. The reproduction README includes a matched-parameter upstream control. Do not ascribe all differences to the algorithm. Both 10 Hz configs differ from their own 5 Hz configs only in skip_lidar_num.

M20 Field: in the offline heavy IMU-loss case, 3575 LiDAR scans and 47501 of 71464 IMU messages remained. Saved-map endpoint distance 0.718 m vs previous recorded comparison 7.136 m. For 135 fixed common keyframes, P90 3D difference relative to full input was 0.389 m vs 3.818 m. This is internal reference consistency, not absolute localization accuracy. No physical trial, independent new route, target ARM64/Foxy, or all-criteria organizer acceptance is claimed.

The frozen native suite passed 39 ordinary plus 14 optional recorded-field checks. The public repackaging preserves exact source patch, test code, configurations, source inventory and scorer; empty layout generation, source and package checks are independently verified. The modified public launcher has not rerun the complete recording.

Extract [libraryf-cold10-repro.zip](libraryf-cold10-repro.zip), verify SHA256SUMS, and follow README.md. ZIP SHA-256: `479b42cff1a9ee30e8e00c971dcc7e418099705f183fcfa3463057501ba3fd51`. The archive contains the exact candidate patch, manifest, tests, configs and scorer.
