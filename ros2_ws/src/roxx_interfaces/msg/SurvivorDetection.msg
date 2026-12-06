# One YOLO detection, before depth projection.
#
# Published by roxx_survivor_detector on /roxx/survivor/detections at 10-15 Hz.
# Retained on the topic only as a diagnostic and for the Phase 4A design-review
# replay: the *scored* artefact is SurvivorWorldXY, not this.

std_msgs/Header header

# Bounding box in the RGB image, pixels. x1,y1 = top-left, x2,y2 = bottom-right.
float32 x1
float32 y1
float32 x2
float32 y2

# Class label ("person" for the stock YOLOv6n COCO head, or "survivor" for the
# fine-tuned head) and its score.
string class_label
float32 score

# Depth used for the projection: the stereo Z through the box's bottom-centre
# band, in metres. 0.0 means no usable depth was found and the detection must not
# be projected. This is Z (forward), not the slant range.
float32 depth_m

# True when depth came from the box median rather than the floor band because the
# feet were occluded. Such detections are down-weighted, never dropped silently.
bool depth_low_confidence

# Fraction of the box visible (1.0 = fully in frame). Used to avoid tagging a
# survivor from a sliver of their shoulder at the edge of the image.
float32 visibility
