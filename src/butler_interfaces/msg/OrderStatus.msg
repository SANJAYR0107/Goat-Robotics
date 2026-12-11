# State constants
uint8 STATE_IDLE=0
uint8 STATE_GOING_TO_KITCHEN=1
uint8 STATE_WAITING_KITCHEN_CONFIRM=2
uint8 STATE_GOING_TO_TABLE=3
uint8 STATE_WAITING_TABLE_CONFIRM=4
uint8 STATE_RETURNING_TO_KITCHEN=5
uint8 STATE_RETURNING_HOME=6
uint8 STATE_COMPLETED=7
uint8 STATE_CANCELLED=8
uint8 STATE_FAILED=9

builtin_interfaces/Time stamp
uint8 state
string state_name
string current_target
string[] ordered_tables
string[] pending_tables
string[] delivered_tables
string[] cancelled_tables
string[] timed_out_tables
bool carrying_food
float32 remaining_wait_sec
string detail
