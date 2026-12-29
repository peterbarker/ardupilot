#include "AP_Blackbox.h"

const AP_Param::GroupInfo AP_Blackbox::blackbox_var_info[] = {
    // @Param: BBOX_SPD
    // @DisplayName: Blackbox speed
    // @Description: This is a 3D GPS speed threshold above which the vehicle is marked as armed, to start logging. It is marked as disarmed after 20 seconds below this speed. Set to zero to disable.
    // @Units: m/s
    // @Increment: 1
    // @Range: 0 20
    // @User: Advanced
    AP_GROUPINFO("BBOX_SPD", 1, AP_Blackbox, speed_threshold, 5),

    AP_GROUPEND
};
