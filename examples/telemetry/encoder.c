#include <stdint.h>

// Stand-in for a vendor export. No HARD or ROS headers.
int32_t read_angle(uint32_t channel, double *out) {
    if (channel == 42) *out = 90.0;
    else if (channel == 7) *out = -15.0;
    else return -8;
    return 0;
}
