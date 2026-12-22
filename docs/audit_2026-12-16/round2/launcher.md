# Round 2 audit: launcher (launcher_server, map_bundle, provision)

Scope: `RaspberryPi_ROS2/src/amr_mission_control/launcher_server.py`, `map_bundle.py`, `provision.py` and their tests.
`RaspberryPi_ROS2/scripts/` holds no script that starts or stops ROS (`can-watchdog` and `lidar-id` are hardware tools), so nothing there was in scope.

Line numbers refer to the files after the fixes.

## Findings

| Severity | File:line | What | Status |
|---|---|---|---|
| High | provision.py:235-246 | `sudo -S` reads the password line only when sudo asks for it. Setup first adds a NOPASSWD rule for the job, so later calls did not ask, and the line went to the command. The Pi login password became the first line of `/etc/systemd/system/amr-launcher.service`, which any user on the Pi can read. `chpasswd` got the same extra line, so changing the password could fail. `Remote.run` now tries `sudo -n true` first and sends the password only if sudo needs it. Found by reading the code; not run against a Pi. | FIXED R2-launcher-08-sudo-password-on-stdin |
| High | launcher_server.py:531-554 | A truncated PGM header made `_pgm_header` loop forever. One bad upload or map file hung the thread while it held the maps lock. | FIXED R2-launcher-01-pgm-header-hang |
| High | launcher_server.py:557-564, map_bundle.py:74-85, 123-131 | The `image:` line of a map yaml was used as a path. An uploaded bundle could point it outside the maps folder, and the launcher would then read, overwrite or move that file. A damaged zip could also leave a new yaml next to an old pose graph. | FIXED R2-launcher-02-map-image-path |
| High | launcher_server.py:619-650 | "Save map" ran `ros2` without the robot's `ROS_DOMAIN_ID`. On a robot with a domain set, it could not see the stack and timed out after 60 s. It also checked only the exit code, but slam_toolbox reports a failed write as `result=255` with exit code 0. When overwriting a map, the GUI was told "saved" while the old pose graph stayed. | FIXED R2-launcher-03-save-map-domain-and-result |
| Medium | launcher_server.py:189-235 | If the stack's shell was killed (out of memory, by hand), its ROS processes kept running and held the lidar ports and CAN bus, while the GUI showed "not running". The launcher now stops the leftover process group and shows "stopping" until it is done. | FIXED R2-launcher-04-orphaned-stack-processes |
| Medium | launcher_server.py:750-753 | `POST /api/maps/restore?id=.` passed the check and moved every trashed map folder into the maps folder. Trash ids must now look like `NAME__SECONDS`. | FIXED R2-launcher-05-bad-http-input |
| Medium | launcher_server.py:842-855 | A negative `Content-Length` made the server read until the client hung up, and a stalled upload held the maps lock with no time limit. Negative or non-numeric lengths now get 400, a non-numeric `after` gets 400 instead of 500, and a connection times out after 120 s. | FIXED R2-launcher-05-bad-http-input |
| Low | launcher_server.py:522-528 | The settings and Robot ID files were written in place. A power cut mid-write left a broken file, and the robot came up with no ID. Both are now written to a temporary file, flushed and renamed. | FIXED R2-launcher-06-atomic-settings |
| Low | launcher_server.py:311-339 | Two "open RViz" requests at once could start two copies, and one was never closed. | FIXED R2-launcher-07-rviz-double-start |
| Low | provision.py:456-461 | If removing the temporary NOPASSWD rule failed, nothing said so. The job log now names the file to delete. | FIXED R2-launcher-08-sudo-password-on-stdin |
| Medium | map_bundle.py:20-24, launcher_server.py `NAME_RE` | From round 1: map names accepted a trailing newline, and a small zip could unpack to gigabytes. Both fixes are in the current code. | FIXED 03-map-names-and-bundle-size |
| Medium | provision.py:53-54, 352-358 | From round 1: user name, hostname and new password reached root shell commands unchecked. The checks are in the current code. | FIXED 08-provisioning-input-checks |
| Medium | launcher_server.py:775-780, 968 | No authentication, `Access-Control-Allow-Origin: *`, listening on all interfaces. Anyone on the network, or a web page open in a browser on that network, can start or stop the stack and change maps. Already in the round 1 report. | LEFT (your decision) |
| Low | provision.py:215 | SSH accepts any host key, also on later deploys, and first-time setup sends the password to it. A device posing as the robot would get the password. | LEFT (design decision) |
| Low | launcher_server.py:838 | All map requests share one lock. While a map is being saved (up to about 2 minutes), the map list in the GUI waits. | LEFT (the lock keeps map files consistent) |
| Low | launcher_server.py:619-650 | Overwriting a map is not atomic. The old `.orig.pgm` is removed first, and if the image step fails, the new pose graph stays next to the old image. | LEFT (needs a save-to-temporary rework) |
| Low | launcher_server.py:959-984 | When run by hand, `kill` or a closed terminal ends the launcher without stopping the stack. Ctrl+C stops it properly, and under systemd the whole service group is stopped. | LEFT (manual runs only) |
| OK | launcher_server.py | Launch commands use a checked map name and `shlex.quote`. Map names from URLs are checked before any file access. A second Start waits for a stopping stack or gets 409. | OK |

## Checks run

- `python -m pytest -q RaspberryPi_ROS2/src/amr_mission_control/test`: 86 passed.
- `test_launcher.py`, `test_map_bundle.py` and the new `test_provision.py` alone: 69 passed.
- `python -m pyflakes` on the three source files and their three test files: clean.
- Patches 08 down to 01 reverse cleanly in that order on a copy of the files. Apply or revert them as a series: later ones touch the same lines as earlier ones.
- The real request handler on 127.0.0.1 with temporary folders: status, logs, bad lengths and bodies, image upload, bundle upload and download, rename, duplicate, delete, restore, revert and the refusal cases of launch, restart, RViz and save all answered with the expected codes.
- The `result` field of `SerializePoseGraph` was checked against the slam_toolbox `jazzy` branch.
- Not checked: anything that needs ROS 2, Linux process groups or a Pi. The process-group and sudo fixes are tested with fakes only. Start and stop of a real stack, RViz, provisioning over SSH and the systemd service were not run.

## Patches

`docs/audit_2026-12-16/patches/`: R2-launcher-01-pgm-header-hang, -02-map-image-path, -03-save-map-domain-and-result, -04-orphaned-stack-processes, -05-bad-http-input, -06-atomic-settings, -07-rviz-double-start, -08-sudo-password-on-stdin.

## Added after the GUI library audit

| Severity | File | What | Status |
|---|---|---|---|
| High | launcher_server.py `_save_map` | `map_saver_cli` was called without `--free`, so it wrote `free_thresh: 0.25`. It draws unknown cells as grey 205, which reads back as 0.196. That is below 0.25, so unseen space loaded as free floor and Nav2 could plan through it. Hang1 has 0.196 and is not affected. Maps saved before this fix keep the wrong value: set `free_thresh: 0.196` in their yaml. | FIXED R2-launcher-09-unknown-cells-stay-unknown |
