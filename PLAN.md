# Comparison plan, written before any score was seen (25 December 2026)
- Recordings: quad-easy, quad-medium, quad-hard, math-hard, stairs, cloister (Newer College 2021, OS0-128, IMU of the Alphasense), as for FAST-LIVO2.
- Settings: `newer_college` (authors' values for the 2020 set, section names repaired) and `hilti` (authors' values for HILTI 2023). Both are reported; nothing is tuned.
- Pace: real time. Three runs each, median and range: its threads run beside each other, so runs differ.
- Three outputs: live, loops, final (after its global adjustment). ATE by `ate.evaluate` as for all others, body = the camera's IMU.
- Compared with: slam3d odometry and slam3d with its back end (live alike is compared with live, final with final).
- A map that is broken into several (reset) is reported as such.
