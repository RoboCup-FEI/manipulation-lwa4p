# Whether the gripper holds an object, on the topic `holding_state`,
# published on every change and periodically.
# The server does not publish it yet.

# No real measurement yet, or no fresh one; after the start also when the fingers are neither
# fully open nor fully closed, until a Release.
uint8 UNKNOWN=0

# No object: after Release or a failed Grip, and after the start when the fingers are fully open
# or fully closed.
uint8 EMPTY=1

# Grip succeeded and the fingers still hold the object.
uint8 HOLDING=2

# The object was held and is gone; stays until the next Grip or Release.
uint8 PART_LOST=3

# stamp is the time of the measurement; an old measurement never gets a new stamp.
std_msgs/Header header

uint8 state
