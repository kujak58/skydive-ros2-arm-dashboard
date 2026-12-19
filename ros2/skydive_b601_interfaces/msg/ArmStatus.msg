# State of the control loop and safety handling of one arm.

uint8 STOP_NOT_APPLICABLE = 0  # no fault
uint8 STOP_SENT = 1            # fault: every motor accepted torque off
uint8 STOP_FAILED = 2          # fault: torque off failed on some motor. Cut the power

std_msgs/Header header

# Connection (the connect service opens a port, disconnect closes it)
bool connected           # a bus is open (a port is chosen and every motor answered)
string port              # the port in use, "" while not connected

# Control loop and safety
bool running             # the loop is alive. False while not connected, and after a fault until reconnected
bool armed               # torque is on
bool faulted             # a fault is latched. Connect again (same port) to recover
string error             # why the loop stopped, empty otherwise
uint8 stop
bool command_timed_out   # no command within command_timeout_s while armed (the arm holds)
float64 last_command_age_s  # NaN before the first command
string[] warnings        # e.g. temperatures above temperature_warn_c

# Commands rejected since start (bad names, out of range, torque off, ...)
uint64 rejected_commands
string last_rejection

string pose              # the YAML pose being moved to (move_to_pose), empty otherwise

# Loop timing
uint64 cycles
uint64 overruns
float64 last_cycle_s     # NaN before the first cycle
float64 max_cycle_s      # NaN before the first cycle
