std_msgs/Header header
bool is_executing            # Whether a pick/place operation is active
string phase                 # Current phase: "approach", "grasp", "lift", "move", "place", "retreat"
float64 progress             # Progress 0.0 to 1.0
string product_id            # Product being manipulated
