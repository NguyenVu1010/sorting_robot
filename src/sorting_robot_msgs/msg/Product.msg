string id                    # Unique product identifier
string type                  # Product type (e.g., "red_cube", "blue_cylinder")
string color                 # Color name
string shape                 # Shape name
geometry_msgs/Pose pose      # Current pose in world frame
float64 size                 # Approximate size in meters
bool is_on_conveyor          # Whether product is on the conveyor
bool is_picked               # Whether product is currently held by gripper
string assigned_bin          # Target bin for this product
