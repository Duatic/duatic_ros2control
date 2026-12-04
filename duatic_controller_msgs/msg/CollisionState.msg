# The self-collision detection of one hardware system
# The state values are those of duatic::collision::CollisionDetectionState
uint8 UNAVAILABLE=0  # no detector
uint8 DISARMED=1     # the detector exists, but does not run
uint8 ARMED=2
uint8 FROZEN=3       # frozen by a collision until a release
uint8 RELEASING=4    # only outward motion until all pairs are beyond the release distance

string system  # the <ros2_control> name
uint8 state
# While FROZEN the pair of links that froze the system, else the closest pair within the distance checked (the release
# distance when RELEASING). Empty when there is none, which is always the case when ARMED: a pair within the safety
# distance freezes the system at once
string link_a
string link_b
# [m] between the pair as measured, inf when there is none. For a freeze on a collision predicted for the next cycle
# it is the predicted distance
float64 distance
