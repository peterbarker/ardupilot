#pragma once

#include "../AP_GenericVehicle/AP_GenericVehicle.h"

/*
  A data logger, carried on a vehicle which it does not control.

  The vehicle is marked as armed while it is moving. That starts the
  logger, and makes the EKF treat the vehicle as flying, which gives
  better state estimates than logging while disarmed.
*/
class AP_Blackbox : public AP_GenericVehicle {
public:
    AP_Blackbox();

    static const AP_Param::GroupInfo blackbox_var_info[];

    void init_ardupilot() override;

protected:
    void ahrs_update() override;
    void update_logging_25Hz() override;

private:
    AP_Float speed_threshold;  // BBOX_SPD, m/s

    uint32_t last_moving_ms;   // last time we were above the speed threshold
    bool log_start_pending;    // true if we have yet to log that we started

    void update_running();
    void start(float speed);
    void stop(float speed);

    void Log_Write_State(bool armed);
    void Log_Write_Blackbox();
};
