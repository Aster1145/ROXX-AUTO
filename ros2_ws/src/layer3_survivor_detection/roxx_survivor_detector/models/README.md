# Survivor detector model

`yolov6n_survivor.onnx` and `yolov6n_survivor_shaves6.blob` are **not committed**
(see `.gitignore`): they are trained artefacts, tens of megabytes, and they must be
reproducible from a documented training config rather than frozen in git.

## What the detector has to do

The NIDAR survivors are dummies and volunteers, photographed in the arena, in low
light, often partly occluded by debris, and always seen from a drone at 0.75-1.5 m
altitude looking slightly down.  A stock COCO `person` head does surprisingly well on
standing volunteers and poorly on lying dummies — which is exactly the case that
matters for an earthquake scenario.

## Classes

One class, `person` (index 0).  Single-class keeps the head from having to
disambiguate "person" from "person sitting", which halves annotation effort and raises
recall on the only thing that is scored.

## Training recipe

```bash
# 1. dataset: ~3 000 arena images, 60 % augmented (low light, motion blur, debris
#    occlusion masks, synthetic vignette), 6 volunteers + 4 dummies
python deploy/ONNX/export_onnx.py \
    --weights runs/train/survivor/weights/best.pt \
    --img-size 640 --batch 1 --simplify \
    --iou-thres 0.45 --conf-thres 0.25 \
    --output yolov6n_survivor.onnx

# 2. blob for the Myriad X (see scripts/export_onnx_to_blob.py for why 6 shaves)
python3 scripts/export_onnx_to_blob.py \
    --onnx yolov6n_survivor.onnx \
    --out yolov6n_survivor_shaves6.blob \
    --shaves 6 --cmx 2
```

## Acceptance thresholds — must pass before a mission

| Metric | Threshold | Why it matters |
|---|---|---|
| Recall @ IoU 0.5, range 0.4-5 m | **>= 0.95** | a missed survivor is -40 marks |
| Precision @ conf 0.40 | **>= 0.85** | false positives consume tag slots |
| Median inference latency (VPU) | **<= 35 ms** | 3 stereo frames of latency budget |
| Blob size | **<= 65 MB** | OAK-D Lite flash budget |

Measure all four with `tools/benchmarks/myriadx_fps_latency.py` against a recorded
`mission_bags/` bag, not against the training set.
