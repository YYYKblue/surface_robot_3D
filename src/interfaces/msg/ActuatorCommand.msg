# Complete atomic demand, valid only for the granted token and original deadline.
uint8 STOP=0
uint8 FORWARD=1
uint8 REVERSE=2
uint8 LEFT=3
uint8 RIGHT=4
uint8 FRONT=0
uint8 BOTH=1
uint8 BACK=2
string token
uint64 sequence
builtin_interfaces/Time computed_at
builtin_interfaces/Time valid_until
# Zero means continuous direction until valid_until; never bypasses the TTL.
builtin_interfaces/Time direction_until
uint8 direction
# H7 integer 0..100%; zero neutralizes the four drive thrusters.
uint8 speed_percent
uint8 mode
bool brush_enabled
float64 brush_percent
bool thrust_enabled
float64 thrust_percent
