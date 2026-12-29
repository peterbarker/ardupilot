#include "AP_GenericVehicle.h"

#if HAL_LOGGING_ENABLED

const struct LogStructure AP_GenericVehicle::log_structure[] = {
    LOG_COMMON_STRUCTURES,
};

uint8_t AP_GenericVehicle::get_num_log_structures() const
{
    return ARRAY_SIZE(log_structure);
}

// write messages which should be present at the start of every log
void AP_GenericVehicle::Log_Write_Vehicle_Startup_Messages()
{
#if AP_AHRS_ENABLED
    ahrs.Log_Write_Home_And_Origin();
#endif
#if AP_GPS_ENABLED
    gps.Write_AP_Logger_Log_Startup_messages();
#endif
}

// log attitude, EKF and vibration data
void AP_GenericVehicle::update_logging_25Hz()
{
#if AP_AHRS_ENABLED
    if (logger.should_log(MASK_LOG_ATTITUDE)) {
        ahrs.Write_Attitude(Vector3f{});  // there are no attitude targets
        ahrs.Log_Write();
    }
#endif
#if AP_INERTIALSENSOR_ENABLED
    if (logger.should_log(MASK_LOG_IMU)) {
        ins.Write_Vibration();
    }
#endif
}

// log IMU data
void AP_GenericVehicle::update_logging_50Hz()
{
#if AP_INERTIALSENSOR_ENABLED
    if (logger.should_log(MASK_LOG_IMU)) {
        ins.Write_IMU();
    }
#endif
}

#endif  // HAL_LOGGING_ENABLED
