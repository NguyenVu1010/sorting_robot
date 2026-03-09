string bin_id                # Bin identifier (e.g., "bin_a")
string bin_type              # What type of products this bin accepts
geometry_msgs/Pose pose      # Bin pose in world frame
geometry_msgs/Vector3 size   # Bin dimensions
uint32 capacity              # Maximum number of products
uint32 current_count         # Current number of products in bin
