# hardware/

| Path | What | Generated? |
|---|---|---|
| `bom/bom.csv` | the parts list, as data | no — edited by hand, checked by `tools/check_bom.py` |
| `urdf/roxx_x4.urdf` | the transform tree the nodes see | **yes** — `tools/gen_urdf.py` from `global_frames.yaml` |
| `calibration/README.md` | how to measure the mount, and to what tolerance | no |

The URDF is generated because the camera mount must agree in two places at once: the
geometry the detector uses, and the drawing a person checks the airframe against. Editing it
by hand is how the two drift, and the gate fails if it is stale.
