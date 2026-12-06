# After a hard landing or crash

Written before the first flight, on purpose. The person who most needs this sheet is the
one who is least able to reason about it, and "we will know what to do" is not a plan.

**First: is anyone hurt?** Then: motors disarmed, battery **disconnected** (not just
switched off — a damaged pack can weld a switch closed). A LiPo that has taken an impact is
a fire risk for the next hour, not the next minute: put it outside, on concrete, and do not
put it back in the box.

## 1. Preserve the evidence (2 minutes, before touching anything)

- [ ] Photos of the resting position from four sides, before moving the drone
- [ ] Copy the blackbox: `/var/log/roxx/blackbox.jsonl` → `docs/reports/crash_<date>/`
- [ ] Copy the ROS bag, if one was recording
- [ ] Note the mission phase from the GCS screenshot, and the last `/roxx/mission/exit_reason`
- [ ] Note the time of impact and the time the props stopped

**Do not power the Pi up to "see what happened".** The blackbox is append-only and already
on disk; a power-up risks a short in a damaged harness and, if it works, risks overwriting
the last thing the stack logged.

## 2. Airframe triage (in this order)

- [ ] Battery: puffing, heat, smell. If hot: outside, on concrete, watch for 60 min
- [ ] Motor bells: spin each by hand, listen for grit; check for a bent shaft (a wobbling
      bell at 0.5 mm reads as a 2° attitude oscillation and will crash the next flight)
- [ ] Props: replace **all** of them. A prop that survived is a prop that took a load it was
      not rated for, and the crack is inside the hub where you cannot see it
- [ ] Arms: twist test each; delamination around the motor mount is the common result
- [ ] Frame: check the FC mount (soft mounts compress permanently; replace)
- [ ] Wiring: every connector pulled and reseated; look for a chafed wire at the arm joint
- [ ] Sensors: OAK-D bracket, RPLIDAR tower (a bent tower rotates the 2D scan about the
      wrong axis and *silently* shifts every wall), downward camera focus ring

## 3. What the blackbox tells you

`tools/bag_scripts/blackbox_summary.py <file>` prints the last 30 s as a table. Read it in
this order, because the cause is usually earlier than the symptom:

1. **Watchdog decision** — did it act, and 3 s late? The 3 s `link_lost_rth` is the
   de-escalation ladder working as designed.
2. **Battery** — a sag below `battery_cut_pct` (8 %) under load looks like a brownout that
   the log will call "sensor timeout".
3. **Localisation trust** — did `trustworthy` go false before the first bad command? If so
   the crash is a state estimate failure, not a control failure, and the fix is in
   `roxx_state_fusion`, not in Nav2.
4. **Altitude** — a ToF/flow disagreement produces a slow sink that looks like a controller
   problem; `/roxx/altitude/status` names it.
5. **Commanded vs achieved velocity** — if `cmd_vel` is sane and the drone diverged, suspect
   the estimator; if `cmd_vel` itself is saturating, suspect the controller or a costmap.

## 4. Before the next flight

- [ ] Root cause written down in the flight report, in one sentence a person who was not
      there can understand
- [ ] A test added for it, if it was a software cause. A crash that produces no test
      produces a second crash
- [ ] `tools/run_all_tests.sh` green **including the new test**
- [ ] Full A–H preflight again. Not "the short version because we already flew today"
