# WebXR Teleop Bring-up Procedure

## 1. What this is

One WebXR page in the Oculus Browser provides stereo video *and* controller poses, because the Quest runs a single immersive app and the teleop APK cannot coexist with a video view. The APK path remains the default and is unchanged.

## 2. Ports and tunnels

Video bridge on port 4100, poses on port 4102, both reached as `localhost` in the headset via `adb reverse` (which also satisfies WebXR's secure-context requirement without TLS). `franka-vr` uses `network_mode: host`, so no Docker port mapping is involved.

**`VR_POSE_PORT` is only half the port.** `spike/quest-stereo/index.html` hardcodes `const POSE_PORT = 4102`, and `run.sh` reverses that port. Changing `VR_POSE_PORT` alone moves the listener away from the browser and the uplink goes quiet with no error in the headset — change the page and the `adb reverse` line too, or leave all three at 4102.

## 3. Rebuild first

The pose server needs `websockets`, which this branch added to `franka-vr.dockerfile`. An image
built before that lacks it, and with `VR_POSE_SOURCE=webxr` the node then dies at startup on
`ModuleNotFoundError: websockets`. Run `task mobile-duo:build` (or rebuild the `franka-vr-mobile`
service) before the first WebXR run.

## 4. Environment variables

With defaults:

- `VR_POSE_SOURCE` (default: `apk`) — set to `webxr` to switch to browser poses
- `VR_DRY_RUN` (default: `false`) — set to `true` for safe testing
- `VR_POSE_PORT` (default: `4102`) — pose WebSocket port
- `VR_POSE_MAX_AGE_S` (default: `0.10`) — pose staleness timeout

## 5. Step 1 — video only

1. Start the stereo bridge:
   ```bash
   cd spike/quest-stereo
   ./run.sh
   ```

2. In the headset: open Oculus Browser, navigate to `http://localhost:4100`

3. Confirm the side-by-side 2D preview shows live stereo feeds

4. Press **Enter VR** and verify immersive stereo works

5. Run alignment verification:
   ```bash
   cd spike/quest-stereo
   python3 verify_alignment.py
   ```
   Expected output:
   ```
   left  centre=+0.000 deg  edges=[...] 
   right centre=+0.000 deg  edges=[...]
   divergence between eyes: 0.0000 deg
   PASS: both eyes agree and the image subtends the camera's own field of view
   ```

## 6. Step 2 — browser poses alone

**IMPORTANT:** This step has NOT been exercised with a real headset — the Quest was disconnected during implementation. This is the first real test of browser-side pose uplink.

1. Stop `franka-vr` or ensure `VR_POSE_SOURCE=apk` (default)

2. Run pose echo **in a container** — the host has no `websockets`, so `python3 pose_echo.py`
   fails on the import before it ever listens:
   ```bash
   docker run --rm --network host -v "$PWD:/repo" --entrypoint bash \
     registry.localhost/labs/data-collection:latest -lc \
     '/workspace/.venv/bin/python3 /repo/spike/quest-stereo/pose_echo.py --port 4102'
   ```
   (Run it from the repo root. `--network host` is what lets the `adb reverse` tunnel reach it.)

3. In the headset: navigate to `http://localhost:4100`, press **Enter VR** — **while facing the
   workspace**. WebXR's `local` reference space fixes its yaw at session start, so whichever way
   you are looking when you enter VR becomes "forward" for every pose from then on. A headset
   recentre, or ending and re-entering the session, re-establishes it. Enter VR facing sideways
   and the arms will move along the wrong horizontal axes with no other symptom.

4. Move the right controller and verify the motion table:
   - Move right controller **right** → x increases
   - Move right controller **up** → y increases  
   - Move right controller **away from you** → z decreases
   - **Squeeze grip** → RG=1
   - **Pull trigger** → trig R rises
   - **Push the stick forward (away from you)** → `JS R` second value goes **positive**
   - **Push the stick right** → `JS R` first value goes **positive**
   - **Release everything** → RG=0 and stick reads (0.0, 0.0)

5. Repeat for the left controller: **push forward → `JS L` second value positive**.

   These signs are asserted, not discovered. WebXR's Gamepad API reports the vertical axis as
   −1 when pushed up/forward, so `webxr_frames.buttons_from_payload` negates it once to match
   `base_twist.py`'s "+y is FORWARD" contract and the lift's "+y is up". If forward reads
   **negative** here, that negation has been lost — stop, do not run the base or the lift.

## 7. Step 3 — dry run through the real pipeline  

1. Set environment variables:
   ```bash
   export VR_POSE_SOURCE=webxr
   export VR_DRY_RUN=true
   ```

2. Start `franka-vr` with these settings. Its log must open with one line naming the source, for
   example `pose source: webxr (dry_run=True, port=4102, max_pose_age_s=0.100)`. If it says
   `apk`, the variables did not reach the container.

3. In the headset: navigate to `http://localhost:4100`, press **Enter VR** while facing the
   workspace (see step 2 — `local` space fixes forward at session start).

4. **Why nothing can move:** The clutch is forced open so the arms publish measured-position HOLD, **and** the sticks are zeroed because the base and lift obey the sticks WITHOUT the clutch. A dry run that only opened the clutch would still drive the base across the room.

5. **Read the axis mapping.** At ~2 Hz the node logs each hand raw and mapped into that arm's
   frame:
   ```
   dry run right(r): hand xyz=(+0.100, +0.200, -0.300) -> robot xyz=(+0.300, -0.100, +0.200)
   ```
   Move one hand at a time and confirm, for the corrected map (`rmat_reorder [-3, -1, 2, 4]`):

   | Hand motion | Expected in `robot xyz` |
   |---|---|
   | away from you (hand −z) | first value (**robot +x, forward**) increases |
   | to your right (hand +x) | second value (**robot +y, left**) decreases |
   | upward (hand +y) | third value (**robot +z, up**) increases |

   This is the only place the hand-to-robot axis mapping is checked, so do not skip it.

6. Test movements — confirm:
   - Arms stay at measured positions (HOLD)
   - Base does not creep or move
   - All poses flow through the system but no actuators respond

## 8. Step 4 — first live test

**SAFETY CRITICAL:** Follow this sequence exactly.

1. **Temporarily lower the gain** in `deployments/fr3_mobile_duo/config_vr.yml`:
   ```yaml
   pos_action_gain: 2.0  # was 5.0 — TEMPORARY, must be reverted
   ```

2. Set environment:
   ```bash
   export VR_POSE_SOURCE=webxr  
   export VR_DRY_RUN=false
   ```

3. **Engage ONE arm only** in the controller interface

4. **E-stop in hand** at all times

5. **Test with short grip taps** rather than sustained motion

6. Verify the arm responds to controller poses with reduced sensitivity

**Note:** This gain change is TEMPORARY and MUST be reverted after testing.

## 9. Step 5 — restore and widen

1. **Restore the gain** in `deployments/fr3_mobile_duo/config_vr.yml`:
   ```yaml
   pos_action_gain: 5.0  # restored from temporary 2.0
   ```

2. Restart `franka-vr` to load the restored configuration

3. Engage the **second arm** once the first arm is proven stable

4. Enable **base and lift last** since they move the whole robot. Expected, with a clear floor
   and a hand on the e-stop:

   | Input | Expected motion |
   |---|---|
   | right stick **forward** | base drives **forward** |
   | right stick **right** | base strafes **right** |
   | left stick **right** | base yaws **right** (clockwise seen from above) |
   | left stick **forward/up** | spine lift **rises** |

   Anything opposite means the stick sign is wrong: stop and check `webxr_frames.py` rather than
   compensating in the operator's head.

## 10. What happens when the browser stops

- **Pose source** reports no transforms after 0.10 s.
- **Each arm holds its last target.** `VRPolicy` skips a frame with no transforms, so it stops
  computing new targets — but it keeps publishing, so the mux and the follower do *not* see a
  stale source and neither the 0.5 s mux HOLD nor the 0.5 s follower `FAULT_HOLD` fires. The arm
  stands still because the target stops changing, not because a watchdog tripped.
- **Base and lift** zero at 0.3 s of stick staleness. This one does fire: the age comes from
  `VRPolicy`'s last successful read, which stops advancing during a gap.
- **Re-engage is forced to be clean.** The frame skip also discards the safe buttons, so a grip
  release cannot be delivered while frames are missing. The pose source therefore latches a
  re-engage requirement on any gap: when frames return it sends complete poses with the clutch
  forced open and the sticks zeroed until it sees **both grips actually released**. The arm drops
  to measured-position HOLD, and your next squeeze re-captures the origin.

  Operationally: **after any dropout, let go of both grips before squeezing again.** Nothing will
  move until you do — that is the design, not a fault. The log says
  `release both grips to re-engage`.

**Releasing the grip is always an immediate stop** because the grip is the clutch.

## 11. Known limitations  

- **One browser connection** is honoured at a time — a second page replaces the first
- The page still lives under `spike/quest-stereo/`, which is labelled throwaway; promoting it is a separate decision
- **The teleop APK steals the immersive session** — bring the browser back with:
  ```bash
  adb shell am start -a android.intent.action.VIEW -d http://localhost:4100 com.oculus.browser
  ```
- **First immersive session renders one frame then stalls** — end it and re-enter for healthy 90 fps
- **Forward is fixed at session start.** WebXR `local` space pins its yaw when you press Enter VR,
  so enter it facing the workspace; recentring the headset or re-entering the session redefines it
