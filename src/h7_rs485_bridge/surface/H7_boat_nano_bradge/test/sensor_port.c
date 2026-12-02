/* Host-side IO for the blue IMU timestamp. */
#include <stdint.h>

uint32_t Port_Now(void);
uint64_t ImuPort_LastReadUs(void) { return (uint64_t)Port_Now() * 1000; }
