std_msgs/Header header
uint8 state                  # Current FSM state
string state_name            # Human-readable state name
string current_product_id    # ID of product being processed
string target_bin            # Target bin for current product
float64 cycle_time           # Time spent in current cycle
uint32 total_sorted          # Total products sorted
uint32 total_failed          # Total failed attempts

# State constants
uint8 IDLE=0
uint8 WAITING_FOR_PRODUCT=1
uint8 CLASSIFYING=2
uint8 PICKING=3
uint8 PLACING=4
uint8 RETURNING_HOME=5
uint8 ERROR=6
