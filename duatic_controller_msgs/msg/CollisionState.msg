# The self-collision detection of one hardware system
uint8 UNAVAILABLE=0  # no detector
uint8 DISARMED=1     # the detector exists, but does not run
uint8 ARMED=2
uint8 FROZEN=3       # frozen by a collision until a release
uint8 RELEASING=4    # only outward motion until all pairs are beyond the release distance

string system  # the <ros2_control> name
uint8 state
# While FROZEN the pair of links that froze the system, else the closest pair within the distance checked (the safety
# distance when ARMED, the release distance when RELEASING); empty when there is none
string link_a
string link_b
float64 distance  # [m] between the pair, inf when there is none
