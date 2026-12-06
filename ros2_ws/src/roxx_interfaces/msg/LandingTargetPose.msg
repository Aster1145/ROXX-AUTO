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

# Pose of the marker centre in the frame named by header.frame_id, metres/quaternion.
#
# ALWAYS "odom", never "map" -- and that is a deliberate correction to an earlier
# draft of this interface, which said "map".  Using "map" here is circular: the whole
# job of this message is to *define* where map is (map origin == marker == 0,0,0), so
# it cannot also be expressed in map.  Publishing it in odom makes the information
# flow one-directional and checkable:
#
#   detector:  odom <- base_link <- camera,  PnP gives marker in odom
#   gtsam_align: map_T_odom = inverse(marker_in_odom)   [exactly what we want]
#   anyone downstream: marker in map is (0,0,0) by construction
#
# The landing controller does not use this field at all; it uses range_m/bearing_rad,
# which are body-frame and therefore immune to a map->odom correction during descent.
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
