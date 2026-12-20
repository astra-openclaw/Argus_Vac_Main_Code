# V3.1 read-only Pi integration · 19 December 2026

> **20 December follow-up.** The [V3.2 travel study](V32-LIDAR.md) documents the revised matcher and both independent capture failures. See the [operator handoff](https://github.com/minesoil/Argus.vac-manual/blob/docs/v31-shadow/robot_control/navigation-v31/HANDOFF-V32.md) before continuing. The V3.1 diagnostics below remain read-only.

**No motor output.** This is a separate diagnostic package based on the [offline study](results/2026-12-19-v31/README.md). The active bridge and phone controller are unchanged. The watchdog described below is staged only. The active endpoint can still serve a cached sweep.

## Current status

See the [V3.2 LiDAR study](V32-LIDAR.md) for the follow-up stationary recordings, relative matcher and paired resolution test. The active controller remains unchanged.

### 20 December follow-up after repositioning

With drive power off, 40 of 40 sweeps were complete. The previous near-rear dropout did not recur. Minimum modeled forward and pivot reserves were +17.2 cm and +7.0 cm. No sweep produced an initial wall fit. In a separate set of 20 complete sweeps the best heading scores ranged from 2.722 to 2.885, below the required 5. A synthetic doorway sample scored 48.938 and supported both axes. The score measures consistency of adjacent projected ranges, not localization accuracy. The cause of weak wall support in the room remains open.

The floor check now retains guard and camera issues when a scan fails and reports the reason from the same registration attempt. It exits at the first rejected scan. It distinguishes insufficient straight spans, missing wall-normal axes and ambiguous or absent position corrections. No matching threshold or motion decision changed. The in-memory Pi check stopped on tick one with insufficient wall support, expired calibration and unavailable guard. The controller remained stopped with zero wheel commands. The installed software and isolated files were unchanged. All 422 offline Python tests passed.

### Stationary floor check

With motor power off, run this from the isolated package directory on the Pi.

```sh
../v3-test/.venv/bin/python -B -m argus_avoidance.v3.floor_check --profile ../avoidance/.state/roam.json
```

This eight-second check samples the controller identity and stopped state, camera observations, ESP32 guard, scan sequence, forward clearance, pivot reserve and route availability. It does not calibrate, start or drive. An issue anywhere in the window keeps the result BLOCKED (exit 2). STATIONARY_CHECK_ONLY (exit 0) never authorizes motion. The camera check is an additional diagnostic. The assisted-manual guard does not protect autonomous mode.

The live check returned BLOCKED after 41 ticks. Maximum scan age was 203 ms. Camera frames were fresh but the 15-minute floor calibration had expired. The ESP32 reported the guard unavailable. Minimum forward and pivot bounds were −23.4 cm and −18.4 cm in the unverified model. No strip qualified out of twelve. Move the unpowered chassis to open floor before retesting. The phone Roam button still selects the previous corner trial.

The follow-up suite passed 69 focused PC tests. Four new floor tests and 22 roam tests passed in the isolated Pi copy. This includes a local cancellation arriving during the arm reply. The staged roaming runner now checks again before sending the first drive command. No deployed file changed.

The Pi’s V3.1 checkout matched `f4ed2cf`. The bridge, camera and obstacle preview services were active. The robot reported stopped, wheel commands 0/0, no pending follow request, a 350 ms lease and guard unavailable. No service restart was observed during these checks. The active profile had commissioning disabled. Node 12.22.9 still lacks `Array.at`. No active benchmark matched the targeted process check.

A separate working copy uses the existing Python environment. Run only from that copy on the Pi, using a fresh output directory. This command performs no serial, control or service operation.

```sh
../v3-test/.venv/bin/python -B -m argus_avoidance.v3.shadow .state/check-01 --profile ../avoidance/.state/roam.json --seconds 8
../v3-test/.venv/bin/python -B -m argus_avoidance.v3.shadow .state/replay-01 --replay .state/check-01/capture.jsonl
```

The adapter polls the loopback sweep endpoint at 5 Hz. It reads front angle and sensor offsets from the active profile. It reuses Tracker(16), turn history, the clearance adapter, pivot reserve, stationary reassessment and the supervisor. The starting delay reserve is conservative and remains uncalibrated. No wheel motion is requested, and only the virtual output is treated as stationary. No claim is made about actual motion. An explicit measurement input exists for tests. There is no live odometry feed. A proposed turn stays pending without measured rotation. Healthy scans alone cannot extend the 18-second progress deadline.

The map updates once per second and at termination. It shows an unverified body outline, direction, route when present, free rays, hits, bounds and pivot reserve. The bounds are for the currently evaluated angles. The pivot value tests a forward stopping path. Neither value is a measured physical gap. The independent floor probe tests fresh lane candidates without changing the tracker. Keep all captures, maps and local configuration private.

## Live evidence

| Stopped preview | Observations | Scan ages | Outcome |
| --- | ---: | ---: | --- |
| First | 91 | 102–203 ms | ASSESS → REORIENT → INCOMPLETE at the no-progress deadline |
| Second | 41 | 148–256 ms | ASSESS → REORIENT → TIMEOUT at eight seconds |

Both proposed near-half-turns without executing them. Replays matched summaries and rendered map hashes. Injecting an old sequence or a scan aged by 590 seconds in either recording produced FAULT_STOP with no proposal. Cancellation produced CANCELLED. Supplying a fresh next scan could not restart a terminal session.

The starting cell was observed. The final map estimated 0.3295 m to an occupied cell, below the 0.3307 m planning radius. The grid spacing is 0.05 m, so that difference is not a physical measurement. The second map had 1,159 observed free cells and 183 after clearance filtering. Of 12 candidate strips, five started too far away, five ended too close and two had too little fresh area. No lane survived in either final probe. This explains the current scene only. Keep the radius and clearance checks intact.

## Ethernet disconnect rehearsal

Use the isolated Pi copy with drive power physically off and the operator at the ESP32 Stop page. The optional `argus_avoidance.v3.link_check` monitor reads eth0 carrier, the existing local sweep and state endpoints, and the bridge process ID. It has no drive, arm or calibration operation. Supply a fresh private JSONL output path. Run independently of the SSH session and wait for the baseline before unplugging Ethernet. The monitor exits after at most three minutes plus any in-flight check.

Disconnect Ethernet at the PC, wait five seconds, press phone Stop once, wait ten seconds, then reconnect. Verify the final record after reconnecting. A valid trace includes a connected baseline, carrier loss, an operator-stop transition during the outage, carrier restoration, advancing fresh sweeps, zero wheel commands, stable controller identity and the same bridge process ID at both ends. A missing terminal record is inconclusive. LINK_CHECK_ONLY cannot establish mechanical braking, drive lease expiry, automatic navigation readiness or power isolation.

The December 19 motor-off rehearsal sampled 264 sweeps, 86 during 17.23 seconds of carrier loss. The ESP32 recorded operator Stop 6.23 seconds into the outage. Maximum observed scan age was 203 ms. The bridge PID was unchanged and its restart count remained zero. The following stationary check still failed registration. Twenty additional fresh scans each yielded only one wall-normal axis. The camera calibration was expired and a fresh in-memory trial flagged a region in three validation frames.

## LiDAR fault handling

The staged C1 reader times out after two seconds without an initial revolution or 600 ms without a subsequent revolution of at least 100 nodes. Empty reads, corrupt packets and continuing bytes without rotation cannot refresh the deadline. It clears the cached sweep on failure or exit. The staged HTTP handler rejects sweeps older than 300 ms. The independent preview rejects repeated sequences, stale timestamps, missing input and missed poll deadlines. A fault allows up to five read-only checks for three consecutive fresh scans. Reacquisition cannot resume the session. No automatic sensor resets, power cycles, service restarts or drive rearming are attempted.

The two prior freezes were reported by the operator. [SLAMTEC’s protocol, page 26](https://wiki.slamtec.com/download/attachments/83066883/LR001_SLAMTEC_rplidar_S%26C%20series_protocol_v2.8_en.pdf?api=v2&modificationDate=1700623760126&version=1#page=26) decodes 02 04 00 as protection stop and code 0x0004. The [C1 datasheet, page 16](https://wiki.slamtec.com/download/attachments/83066883/SLAMTEC_rplidar_datasheet_C1_v1.0_en.pdf?api=v2&modificationDate=1700531479533&version=1#page=16) lists unstable or slow scanning and low supply as possible triggers. Neither document assigns this exact code to a cause. The power-source change has not established root cause or long-duration reliability.

## Checks, rollback and blockers

40 focused tests passed on both machines, covering the watchdog, shadow session, bridge and V3.1 contracts. The firmware source defines a 350 ms command lease, 800 ms guard expiration and 900 ms Mega timeout. The ESP32 state reports commanded wheel values. The Mega source drives steppers without reporting measured wheel travel. The exact flashed builds were not established.

Stop the foreground preview with Ctrl+C and leave the isolated directory inactive. No service rollback is needed. The private rollback archive contains the original active Python package, profile, hand-written previews and prior preview outputs. Verify it with `tar -dzf` from the parent of the active package before any later changes. Extract to a separate directory for review, never over the running service.

Before considering powered work, resolve guard availability, verify firmware and physical geometry, establish independent movement feedback and test the acquisition failure path under supervision. The staged watchdog still requires a separately authorized installation and verification. No live drive adapter is armed or connected.
