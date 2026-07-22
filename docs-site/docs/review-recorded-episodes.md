# Review recorded episodes

The Episodes page can replay a saved demonstration in an embedded Rerun viewer. Replay is an
offline operation: it reads the episode MCAP and does not publish ROS commands or affect the
robot control loop.

!!! note "Always available in `fr3_droid`"
    The unified stack always runs `episode-viz`. Policy mode disables new
    recording but does not disable replay of existing episodes.

## Open a replay

1. Start `fr3_droid` and open <http://localhost:4000/episodes>.
2. Select a saved episode.
3. Press **Show replay**. The first open converts the MCAP to a Rerun `.rrd` file and can take
   several seconds.
4. Use **Open in new tab** when you want the viewer to use the full browser window.

The viewer shows:

- the recorded FR3 joint motion as an animated robot;
- wrist and both exterior camera streams;
- external joint torque plots;
- the measured Robotiq gripper knuckle angle and an approximate finger animation.

The robot model includes a Franka Hand visual rather than a Robotiq 2F-85 model. Treat the plotted
knuckle angle as the gripper ground truth; the finger animation is only an approximation.

## Raw and processed episodes

`episode-viz` first looks under `raw_episodes/`. If the processor has already purged the raw bag,
it falls back to `processed_episodes/`.

Processed replay currently requires packet-copied **H.264** video and the
`reversibility_data` frame timestamps written by the data processor. Processed AV1 streams are
not yet supported and fail explicitly instead of being replayed with guessed timing.

## Replay cache

Converted recordings are cached under `<DATA_ROOT>/viz_cache`. The default cache budget is
2 GiB; the oldest files are removed after conversion when the budget is exceeded. Cache files
are derived data and can be deleted safely.

The source episode data is mounted read-only in the replay container.

## Service checks

```bash
curl http://localhost:4100/healthz
task logs SERVICE=episode-viz
```

The default port is `4100`. Set `EPISODE_VIZ_PORT` in
`deployments/fr3_droid/.env` to change it for both the service and UI.

With a known episode UUID, the standalone viewer is:

```text
http://<station-host>:4100/viewer/<episode-uuid>
```

See [Troubleshooting](troubleshooting.md#episode-replay-does-not-load) if the viewer remains
blank or reports that the episode cannot be found.

---

Next: [Run policy inference](run-policy-inference.md){ .md-button }
