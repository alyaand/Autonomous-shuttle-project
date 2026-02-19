# Constants for Gears
uint8 GEAR_NEUTRAL = 0
uint8 GEAR_FORWARD = 1
uint8 GEAR_REVERSE = 2

# Message Fields
std_msgs/Header header
bool  estop              # 1 for estop
uint8 gear
uint8 brake_raw          # Range: 0-255
uint8 pedal_raw          # Range: 0-255
int16 steering_deg       # Range: -15 to 15