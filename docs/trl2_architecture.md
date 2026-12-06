# Architecture, and the four decisions that shaped it

This is not a package catalogue — the ICD (`docs/system_icd.md`, generated) is that. This
document is the *why*, and in particular the decisions where the obvious choice would have
lost points or crashed the aircraft.

---

## The shape

```
        ┌─────────── sensors ───────────┐
        OAK-D Lite      RPLIDAR C1      IMX708 down     VL53L1X + PMW3901
        (stereo+RGB-D)  (360° 2D scan)  (landing)       (height + ground velocity)
             │               │               │                │
        ┌────▼───────────────▼───────────────▼────────────────▼────┐
        │  L1  VIO ─┐                                              │
        │           ├─► EKF (health-gated) ─► odom→base_link       │
        │  LIDAR odom┘        │                                    │
        │                     └─► GTSAM align ─► map→odom  (only writer)
        └────────────────────────────┬─────────────────────────────┘
                                     │
        ┌────────────────────────────▼─────────────────────────────┐
        │ L2   cartographer_ros (Lua cfg) ─► grid_extractor ─► /roxx/map/grid
        │      rtabmap (loop closure, config only)
        └────────────────────────────┬─────────────────────────────┘
                                     │
        ┌────────────────────────────▼─────────────────────────────┐
        │ L3   survivor detector ─► dedup ─► reporter ─► A01..O15  │
        └────────────────────────────┬─────────────────────────────┘
                                     │
        ┌────────────────────────────▼─────────────────────────────┐
        │ L4   frontier planner (FUEL TSP) ─► NBV (information)     │
        │ L6   Nav2 (MPPI DiffDrive, 1 m corridors)                 │
        └────────────────────────────┬─────────────────────────────┘
                                     │
        ┌────────────────────────────▼─────────────────────────────┐
        │ L5   marker detector ─► origin anchor ─► landing ctrl     │
        │ L6   mission manager (PREFLIGHT…DONE) ─► watchdog (Rust)  │
        └───────────────────────────────────────────────────────────┘
                                     │
                              GCS (read-only HTTP)
```

---

## Decision 1: `map` is the ArUco marker, and one node owns `map→odom`

The scored grid is registered to the ArUco at the exit. So the cheapest correct thing is to
make the marker *be* the origin: `map` (0,0,0) is the marker centre, `+X` is the exit
direction. Return-to-origin and autonomous exit then become the same manoeuvre, which is
one fewer distinct thing to get wrong at the end of a 30-minute mission.

The consequence, and the decision that follows from it: **exactly one node may publish
`map→odom`**, `roxx_gtsam_align`. Two publishers is not a crash — it is worse. Both streams
are individually smooth and self-consistent; the consumer takes whichever arrived last, and
the drone appears to teleport between two worlds with no error anywhere. This actually
happened in this repository: `aruco_origin_anchor` was broadcasting `map→odom` as a static
transform while GTSAM broadcast it as a live one. `tools/check_wiring.py` now fails the
gate on a second publisher, and the anchor publishes an *observation*
(`/roxx/origin/anchor`) that GTSAM consumes.

The same argument applies to `odom→base_link`: the EKF owns it, VIO has `publish_tf:
false`, and the config says so where a reader will find it.

## Decision 2: the watchdog has no ROS dependency

Every component in this stack can stop. The watchdog is the one that must not. It therefore
does not link DDS, does not share an allocator with rclpy, and runs at 50 Hz in its own
process, SCHED_FIFO 88 on core 0 — higher priority than anything that flies the drone, so
when the Pi is overloaded the thread that gets scheduled is the one that can stop it.

The price is that its decisions have to leave the process somehow. They leave through the
blackbox file, which already exists, already fsyncs decisions, and already survives a power
cut. `roxx_watchdog_bridge` tails it and republishes. 30 ms of latency against a 300 ms
fastest ladder step.

And when the bridge dies, the consumers see *silence* — which the mission manager and the
GCS both treat as unknown, not as continue. A latched "everything is fine" outliving its
source is the exact failure mode this design exists to prevent.

## Decision 3: precision landing is a separate, scalar problem below commit height

Nav2 plans in 2D on a 4 m rolling costmap. It cannot express "descend 5 cm and shift left
3 cm", and asking it to is how drones land on their own prop guards. Below **commit height
0.18 m** the landing controller stops using Nav2 entirely: the descent is open-loop on the
last good marker pose, the horizontal loop is a bearing controller, and the profile is a
table (`landing_profile.hpp`), not a planner.

The consequence that took a rewrite to accept: **the image quality gate must not apply
below commit.** In the last centimetre the pad fills the frame with a single edge, and a
pose fitted to one edge has an unobservable axis — so the gate *correctly* calls that frame
unusable. Enforcing the gate all the way down would hover the drone forever a centimetre
above the pad. The gate protects a decision; past commit, there is no longer a decision to
protect.

## Decision 4: the GCS is a read-only view, and it is part of the scored deliverable

50 points, all-or-nothing: the grid *and* the tags must be visible. So the GCS ships with
the mission (`full_mission.launch.py` starts it), it subscribes to a fixed allowlist, and
it exposes no write path at all — not a disabled one, not a "confirm" one. Brief 4 forbids
operator intervention; the cleanest enforcement is a process that contains no publisher.

The page is a single HTML string with no external dependency, because the judge's phone is
not going to load a CDN inside a metal-framed building. Staleness is computed server-side
and every panel greys out on its own: a frozen altitude that reads as a healthy hover is
how an operator stops looking.

---

## What is deliberately *not* built

* **A custom Nav2 BT plugin.** An earlier draft's trees referenced `<LocalisationTrusted/>`
  and `<LandInPlace/>`. Neither exists in Nav2, and a tree naming a missing node fails to
  load *entirely*: bt_navigator comes up and the drone never moves. The trust gate lives in
  the frontier planner, which refuses to publish a goal while trust is false — where it can
  actually be enforced. The descent lives in `roxx_landing_ctrl`'s service, called by the
  mission manager.
* **A map server.** It would race `grid_extractor` for `/map`.
* **AMCL.** It would publish a competing `map→odom` against GTSAM; see Decision 1.
* **A second SLAM stack doing the same job.** Cartographer maps; RTAB-Map does loop closure
  and vertical clearance; neither is asked to do the other's work.

## Failure philosophy

Every subsystem is asked one question: *what does this do when its input is wrong?*

| Component | Wrong input | Behaviour |
|---|---|---|
| EKF | VIO drifts | NIS gate: suspect → inflate → reject; publishes `trustworthy=false` |
| Frontier planner | no trusted pose, or a stale map | publishes no goal, says why |
| Survivor dedup | two detections of one person | merges at 0.60 m, never withdraws a tag |
| Landing | marker lost mid-descent | holds altitude rather than descending on the last pose |
| Downward cam | blurred or stalled | publishes `usable=false`; silence becomes `false` after 0.20 s |
| Mission manager | Nav2 never returns | budget per phase, forced return at max − 120 s |
| Watchdog | any of the above, plus a dead link | escalates on a ladder with a 3 s de-escalation |
