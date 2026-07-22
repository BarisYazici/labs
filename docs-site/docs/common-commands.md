# Managing the stack

Once `fr3_droid` is up (see [Start teleoperation](start-teleop.md)), you'll manage it as a set of
named Docker containers:

- **Robot side:** `franka-vr`, `franka-policy`, `control-source-mux`, `franka-robot`,
  `controller-coordinator`, `zed-camera`, `robotiq-gripper`
- **Pipeline:** `data-collection`, `data-collection-ui`, `data-recorder`, `data-processor`,
  `episode-viz`, `postgres`

All commands below are run from the **repo root** unless noted otherwise.

## View logs

```bash
task logs SERVICE=franka-vr
```

This wraps `docker logs -f <name>` against the container's actual name — it checks `docker ps`
first and prints the list of running containers if `SERVICE` isn't currently up.

## Shell into a container

```bash
task exec SERVICE=franka-robot
```

Wraps `docker exec -it <name> bash`. Same "must already be running" check as `task logs`.

## Restart one container

```bash
task restart SERVICE=franka-vr
```

At the repo root, `restart` is `stop` followed by `start` for that `SERVICE`: it brings the
individual service's own `docker compose` project down, rebuilds its image (`start` depends on
`build`), then brings it back up. This is the same per-service compose project used by
`task build`/`task start` — handy for iterating on one service in isolation.

There's also a deployment-scoped alternative, run from `deployments/fr3_droid`:

```bash
task restart-prod SERVICE=franka-vr
```

This runs a plain `docker restart franka-vr` against the actual running station container — see
the warning below before reaching for this to apply a code change.

## Stop one / stop all

```bash
task stop SERVICE=franka-vr   # stop just that service
task stop                     # no SERVICE: stops fr3_droid
```

With no `SERVICE`, `task stop` runs
`docker compose -p fr3_droid down --remove-orphans`. Runtime source changes use
the operator mode control and do not restart containers.

!!! warning "Common footgun: rebuilding doesn't restart the container"
    A plain `task restart` / `docker restart` against the **running station container** does
    **not** pick up a newly built image — `docker restart` just restarts the existing container
    process on whatever image it already has loaded. Rebuilding alone (`task build`) doesn't touch
    a container that's already running, either.

    To actually apply a code change to the live `fr3_droid` stack, rebuild **and** recreate the
    container:

    ```bash
    task build SERVICE=franka-vr          # rebuild the image
    # then recreate the container (one of):
    docker compose up -d --force-recreate franka-vr   # from deployments/fr3_droid
    # or simply bring the whole stack back up:
    task start-droid
    ```

## Worked examples

=== "Restart the VR container"

    ```bash
    task build SERVICE=franka-vr
    docker compose up -d --force-recreate franka-vr   # from deployments/fr3_droid
    task logs SERVICE=franka-vr                       # confirm it came back up clean
    ```

=== "Restart the robot container"

    ```bash
    task build SERVICE=franka-robot
    docker compose up -d --force-recreate franka-robot   # from deployments/fr3_droid
    task logs SERVICE=franka-robot                       # confirm it came back up clean
    ```

=== "Rebuild the replay viewer"

    ```bash
    task build SERVICE=episode-viz
    docker compose up -d --force-recreate episode-viz   # from deployments/fr3_droid
    curl http://localhost:4100/healthz
    ```

`episode-viz` reads episodes from `DATA_ROOT` and writes only its derived cache under
`<DATA_ROOT>/viz_cache`. Deleting that cache is safe; the next replay request regenerates it.

---

Next: [Troubleshooting](troubleshooting.md){ .md-button }
