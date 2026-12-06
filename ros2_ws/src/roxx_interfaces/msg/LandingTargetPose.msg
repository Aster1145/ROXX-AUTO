# A precision-landing target derived from the nested ArUco marker.
#
# Published by roxx_marker_detector on /roxx/landing/target when a marker is
# visible, and consumed by roxx_landing_ctrl.  This is also the message that
# implements the L5 "ArUco (0,0,0) origin anchor": the first detection fixes the
# map origin, subsequent detections measure drift from it.

std_msgs/Header header

# Marker id actually decoded. The nested marker carries ids N (outer, 6x6) and
# N+1 (inner, 4x4); a match on either is accepted, both is a strong match.
uint16 marker_id

# Pose of the marker centre in the "map" frame, metres / quaternion.
geometry_msgs/Pose pose

# Distance and bearing from the drone to the marker centre, in the body frame.
# The landing controller works in body frame so a Nav2 pose correction does not
# invalidate an in-progress descent.
float32 range_m
float32 bearing_rad

# Detector confidence 0..1, combining marker perimeter and reprojection error.
float32 confidence

# True when this detection is good enough to (re)anchor the map origin at 0,0,0.
# Only the origin-anchor state machine acts on it, and only once per mission.
bool valid_for_origin_anchor

# True when the pose is good enough to close the landing loop (needs the inner
# marker and a confidence above the configured floor).
bool valid_for_landing

# Pixel-space error of the marker centre from the image centre, normalised to
# [-1, 1]. Drives the landing PID before the marker is large enough for a stable
# PnP pose.
float32 pixel_error_x
float32 pixel_error_y
