# A confirmed survivor in the map frame, already converted to a 1 m grid cell.
#
# THIS IS THE SCORED MESSAGE.  Phase 4D criterion 1 (240 marks) is awarded per
# survivor whose position is *and* whose grid reference is correct, so grid_ref
# is computed onboard and published, never derived by the GCS.
#
# Published by roxx_survivor_detector (survivor_map_reporter.py) on
# /roxx/survivor/tagged when a survivor is confirmed, and re-published at 1 Hz so
# a late-joining GCS still shows every tag.

std_msgs/Header header

# Monotonic id assigned by the deduplicator. Stable for the whole mission.
uint8 survivor_id

# Position in the "map" frame (metres). Derived from GTSAM-aligned VIO + OAK-D
# depth; the map origin is the ArUco marker at (0,0,0).
float32 x
float32 y

# Arena grid reference of the 1 m x 1 m cell containing (x, y): "A01" .. "O15".
# Column letter is x, two-digit row is y+1.
string grid_ref

# Cell indices, for the GCS to draw without re-parsing the string.
uint8 cell_i
uint8 cell_j

# Number of independent observations merged into this survivor, and the best
# detector score seen. Both are shown in the GCS so the operator can judge
# confidence without touching anything.
uint16 observations
float32 confidence

# Seconds since mission start when first/last seen.
float32 first_seen_s
float32 last_seen_s

# True when the drone has actually flown within `tag_confirm_radius` of the
# survivor, which is what turns a detection into a tag the jury will credit.
bool confirmed_in_person
