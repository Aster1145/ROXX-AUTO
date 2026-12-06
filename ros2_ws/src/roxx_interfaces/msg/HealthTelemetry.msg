# Consolidated health + mission progress, published at 2 Hz on /roxx/health.
#
# The GCS renders this as the mission-progress panel, and roxx_watchdog_rs
# subscribes to it as one of its inputs.  Everything the operator needs to decide
# "abort or continue" must be in this message; the operator is not permitted to
# look at any other screen (Brief 4).

std_msgs/Header header

# --- mission --------------------------------------------------------------
# One of: IDLE, ANCHOR, EXPLORE, RETURN, LAND, DONE, ABORT
string mission_state
float32 elapsed_s
float32 time_left_s
float32 explored_area_m2
float32 coverage_pct            # explored_area / arena_footprint
uint8 survivors_found
uint8 survivors_target          # 6

# --- power ----------------------------------------------------------------
float32 battery_pct
float32 voltage_v
float32 current_a
float32 estimated_endurance_s   # from battery_endurance_guard.py

# --- localisation quality -------------------------------------------------
string odom_source             # "vio_gtsam", "vio", "lidar_odom", "dead_reckon"
float32 position_sigma_m
float32 yaw_sigma_rad
uint16 gtsam_loop_closures
float32 gtsam_residual
bool origin_anchored           # ArUco (0,0,0) locked

# --- perception health ----------------------------------------------------
float32 detection_rate_hz
float32 depth_valid_pct
float32 lidar_rate_hz
bool camera_ok
bool lidar_ok

# --- link -----------------------------------------------------------------
float32 link_quality_pct
float32 telemetry_age_s

# --- safety ---------------------------------------------------------------
bool geofence_ok
bool watchdog_ok
string watchdog_state          # "OK", "WARN_BATTERY", "WARN_LINK", "TRIGGERED_RTH", "TRIGGERED_LAND"
uint8 abort_flags              # bitfield, see docs/system_icd.md
