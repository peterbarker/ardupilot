# this is an include file for building AP_GenericVehicle on a board
# which also supports other vehicles.  It removes the features which
# AP_GenericVehicle does not have, and those which need them:
#
#   ./waf configure --board BOARD --extra-hwdef=libraries/AP_HAL_ChibiOS/hwdef/include/genericvehicle.inc
#   ./waf --targets bin/genericvehicle

undef AP_ARMING_ENABLED
define AP_ARMING_ENABLED 0

undef AP_MISSION_ENABLED
define AP_MISSION_ENABLED 0

undef AP_SRV_CHANNELS_ENABLED
define AP_SRV_CHANNELS_ENABLED 0

undef AP_RC_CHANNEL_ENABLED
define AP_RC_CHANNEL_ENABLED 0

# some boards force these on, but they need RC input:
undef AP_CAMERA_RUNCAM_ENABLED
define AP_CAMERA_RUNCAM_ENABLED 0
undef HAL_CRSF_TELEM_ENABLED
define HAL_CRSF_TELEM_ENABLED 0
undef HAL_CRSF_TELEM_TEXT_SELECTION_ENABLED
define HAL_CRSF_TELEM_TEXT_SELECTION_ENABLED 0
undef HAL_GHST_TELEM_ENABLED
define HAL_GHST_TELEM_ENABLED 0
undef OSD_PARAM_ENABLED
define OSD_PARAM_ENABLED 0

# forced on by minimize_common.inc, but calculated from servo output:
undef AP_BATTERY_SYNTHETIC_CURRENT_ENABLED
define AP_BATTERY_SYNTHETIC_CURRENT_ENABLED 0
