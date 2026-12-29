#pragma once

#include <AP_BattMonitor/AP_BattMonitor.h>
#include <AP_Vehicle/AP_Vehicle.h>

#include "Parameters.h"
#include "GCS_GenericVehicle.h"

class AP_GenericVehicle : public AP_Vehicle {
public:
    AP_GenericVehicle();

    // bits in LOG_BITMASK
    enum LogBit : uint32_t {
        MASK_LOG_ATTITUDE = (1U<<0),
        MASK_LOG_GPS      = (1U<<1),
        MASK_LOG_IMU      = (1U<<2),
        MASK_LOG_PM       = (1U<<3),
        MASK_LOG_COMPASS  = (1U<<4),
        MASK_LOG_CURRENT  = (1U<<5),
    };

    Parameters g;
    static const AP_Param::Info var_info[];
    AP_Param param_loader {var_info};

    void load_parameters() override;

    // begin stuff it would be nice not to have in the build:

    // set_mode *must* set control_mode_reason
    bool set_mode(const uint8_t new_mode, const ModeReason reason) override {
        return false;
    }
    uint8_t get_mode() const override { return 0; }

    void init_ardupilot() override;

#if AP_SCHEDULER_ENABLED
    static const AP_Scheduler::Task scheduler_tasks[];
    void get_scheduler_tasks(const AP_Scheduler::Task *&tasks, uint8_t &task_count, uint32_t &log_bit) override;
#endif

#if HAL_GCS_ENABLED
    // GCS selection
    GCS_GenericVehicle _gcs; // avoid using this; use gcs()
    GCS_GenericVehicle &gcs() { return _gcs; }
#endif

#if AP_BATTERY_ENABLED
    // there are no failsafe actions, but the library calls the handler
    void handle_battery_failsafe(const char *type_str, const int8_t action) {}
    AP_BattMonitor battery{MASK_LOG_CURRENT,
                           FUNCTOR_BIND_MEMBER(&AP_GenericVehicle::handle_battery_failsafe, void, const char*, const int8_t),
                           nullptr};
#endif

    // parameters belonging to a subclass, which should set both of
    // these in its constructor. The names get no prefix.
    void *subclass_params;
    const AP_Param::GroupInfo *subclass_var_info;

protected:

#if AP_AHRS_ENABLED
    // called at the main loop rate
    virtual void ahrs_update();
#endif

#if HAL_LOGGING_ENABLED
    virtual void update_logging_25Hz();
    virtual void update_logging_50Hz();
#endif

private:

#if HAL_LOGGING_ENABLED
    static const struct LogStructure log_structure[];
    const AP_UInt32 &get_log_bitmask() override { return g.log_bitmask; }
    const struct LogStructure *get_log_structures() const override {
        return log_structure;
    }
    uint8_t get_num_log_structures() const override;
    void Log_Write_Vehicle_Startup_Messages();
#endif

#if AP_GPS_ENABLED
    uint32_t gps_log_bit() const override { return MASK_LOG_GPS; }
#endif

#if AP_AHRS_ENABLED
    void set_home_if_unset();
#endif

#if AP_COMPASS_ENABLED
    void update_compass();
#endif
};
