/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */
#include "AP_Blackbox.h"

#if !HAL_LOGGING_ENABLED || !AP_GPS_ENABLED || !AP_AHRS_ENABLED || !AP_SCHEDULER_ENABLED
#error "AP_Blackbox needs logging, GPS, AHRS and the scheduler"
#endif

#if AP_ARMING_ENABLED || AP_SRV_CHANNELS_ENABLED
#error "AP_Blackbox sets the armed state itself, so must not be used with AP_Arming or servo outputs"
#endif

#include <AP_Arming/AP_Arming.h>

extern const AP_HAL::HAL& hal;

// how long the speed must stay low before we stop
static constexpr uint32_t BLACKBOX_STOP_MS = 20000;

// EKF defaults which ArduPlane uses and which differ from the
// defaults for a vehicle of unknown type
static const struct AP_Param::defaults_table_struct blackbox_defaults[] = {
#if HAL_NAVEKF2_AVAILABLE
    { "EK2_MAG_CAL",       0 },
    { "EK2_CHECK_SCALE", 150 },
#endif
#if HAL_NAVEKF3_AVAILABLE
    { "EK3_ALT_M_NSE",     3 },
    { "EK3_MAG_CAL",       0 },
    { "EK3_CHECK_SCALE", 150 },
#endif
};

AP_Blackbox::AP_Blackbox()
{
    AP_Param::setup_object_defaults(this, blackbox_var_info);
    subclass_params = this;
    subclass_var_info = blackbox_var_info;
}

// set up the AHRS for a fixed-wing aircraft before it is initialised
void AP_Blackbox::init_ardupilot()
{
    AP_Param::set_defaults_from_table(blackbox_defaults, ARRAY_SIZE(blackbox_defaults));

    ahrs.set_vehicle_class(AP_AHRS::VehicleClass::FIXED_WING);
    ahrs.set_fly_forward(true);

    AP_GenericVehicle::init_ardupilot();
}

// called at the main loop rate
void AP_Blackbox::ahrs_update()
{
    AP_GenericVehicle::ahrs_update();
    update_running();
}

// add our messages to the 25Hz logging
void AP_Blackbox::update_logging_25Hz()
{
    AP_GenericVehicle::update_logging_25Hz();
    Log_Write_Blackbox();
}

// start and stop based on GPS speed
void AP_Blackbox::update_running()
{
    // the logger opens its file in another thread, so this has to wait
    if (log_start_pending && logger.logging_started()) {
        log_start_pending = false;
        Log_Write_State(true);
    }

    const uint32_t now_ms = AP_HAL::millis();
    const bool running = hal.util->get_soft_armed();
    const float speed = gps.status() >= AP_GPS_FixType::FIX_3D ? gps.velocity().length() : 0;

    if (is_positive(speed_threshold) && speed > speed_threshold) {
        last_moving_ms = now_ms;
        if (!running) {
            start(speed);
        }
        return;
    }

    if (running && now_ms - last_moving_ms > BLACKBOX_STOP_MS) {
        stop(speed);
    }
}

// mark the vehicle as armed, so that logging starts
void AP_Blackbox::start(const float speed)
{
    // move home to here, as we may have been powered up elsewhere. The
    // altitude comes from the GPS, as the AHRS altitude depends on
    // the barometer calibration which is about to be reset
    Location loc;
    if (!ahrs.home_is_locked() && ahrs.get_location(loc)) {
        loc.set_alt_cm(gps.location().alt, Location::AltFrame::ABSOLUTE);
        UNUSED_RESULT(ahrs.set_home(loc));  // the old home is kept if it fails
    }

    // remove any barometer drift since boot
    barometer.update_calibration();
    ahrs.resetHeightDatum();

    hal.util->set_soft_armed(true);
    logger.set_vehicle_armed(true);
    AP_Notify::flags.armed = true;
    log_start_pending = true;

    GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "BlackBox: arming at %.1f m/s", speed);
}

// mark the vehicle as disarmed; the logger carries on for a while
void AP_Blackbox::stop(const float speed)
{
    Log_Write_State(false);
    log_start_pending = false;

    logger.set_long_log_persist(true);
    hal.util->set_soft_armed(false);
    logger.set_vehicle_armed(false);
    AP_Notify::flags.armed = false;

    GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "BlackBox: disarming at %.1f m/s", speed);
}

// log arming and disarming in the same way as AP_Arming
void AP_Blackbox::Log_Write_State(const bool armed)
{
    const struct log_Arm_Disarm pkt {
        LOG_PACKET_HEADER_INIT(LOG_ARM_DISARM_MSG),
        time_us    : AP_HAL::micros64(),
        arm_state  : armed,
        arm_checks : 0,
        forced     : true,
        method     : uint8_t(AP_Arming::Method::BLACKBOX),
    };
    logger.WriteCriticalBlock(&pkt, sizeof(pkt));
    logger.Write_Event(armed ? LogEvent::ARMED : LogEvent::DISARMED);
}

// log the vehicle state. This is split across two messages, as there
// are too many fields for one, but they have the same timestamp
void AP_Blackbox::Log_Write_Blackbox()
{
    Location loc;
    Vector3f vel;
    float alt;
    if (!ahrs.get_location(loc) ||
        !ahrs.get_velocity_NED(vel) ||
        !loc.get_alt_m(Location::AltFrame::ABSOLUTE, alt)) {
        return;
    }

    const uint64_t now_us = AP_HAL::micros64();

    // @LoggerMessage: BBX1
    // @Description: BlackBox data1
    // @Field: TimeUS: Time since system startup
    // @Field: Lat: Latitude
    // @Field: Lon: Longitude
    // @Field: Alt: altitude above sea level
    // @Field: Roll: euler roll
    // @Field: Pitch: euler pitch
    // @Field: Yaw: euler yaw
    // @Field: VN: velocity north
    // @Field: VE: velocity east
    // @Field: VD: velocity down
    logger.WriteStreaming("BBX1", "TimeUS,Lat,Lon,Alt,Roll,Pitch,Yaw,VN,VE,VD",
                          "sDUmdddnnn",
                          "FGG-------",
                          "QLLfffffff",
                          now_us,
                          loc.lat, loc.lng, alt,
                          degrees(ahrs.get_roll_rad()),
                          degrees(ahrs.get_pitch_rad()),
                          degrees(ahrs.get_yaw_rad()),
                          vel.x, vel.y, vel.z);

    // @LoggerMessage: BBX2
    // @Description: BlackBox data2
    // @Field: TimeUS: Time since system startup
    // @Field: GyrX: X axis gyro
    // @Field: GyrY: Y axis gyro
    // @Field: GyrZ: Z axis gyro
    // @Field: AccX: accel X axis (front)
    // @Field: AccY: accel Y axis (right)
    // @Field: AccZ: accel Z axis (down)
    const auto &gyro = ahrs.get_gyro();
    const auto &accel = ahrs.get_accel();
    logger.WriteStreaming("BBX2", "TimeUS,GyrX,GyrY,GyrZ,AccX,AccY,AccZ",
                          "skkkooo",
                          "F------",
                          "Qffffff",
                          now_us,
                          degrees(gyro.x), degrees(gyro.y), degrees(gyro.z),
                          accel.x, accel.y, accel.z);
}
