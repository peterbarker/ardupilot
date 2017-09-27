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
/*
 *   AP_Common.cpp - common utility functions
 */


#include <AP_HAL/AP_HAL.h>
#include "AP_Common.h"
#include <AP_GPS/AP_GPS.h>
#include <GCS_MAVLink/GCS.h>

extern const AP_HAL::HAL& hal;

/*
  Return true if value is between lower and upper bound inclusive.
  False otherwise.
*/
bool is_bounded_int32(int32_t value, int32_t lower_bound, int32_t upper_bound)
{
    if ((lower_bound <= upper_bound) &&
        (value >= lower_bound) && (value <= upper_bound)) {
        return true;
    }

    return false;

}

/*
  Returns true if the system time was reset by this call to
  set_system_clock_from_gps
*/
void set_system_clock_from_gps(AP_GPS &gps)
{
    // if we have a 3d lock
    if (gps.status() >= AP_GPS::GPS_OK_FIX_3D) {
        // set system clock for log timestamps and time-based navigation
        const uint64_t gps_timestamp = gps.time_epoch_usec();
        const uint64_t current_rtc_ms = hal.util->get_system_clock_ms();
        const int64_t delta_us = current_rtc_ms*1000-gps_timestamp;

        if (abs(delta_us) < 100) {
            // don't adjust clock too often
            goto out;
        }
        if (abs(delta_us) > 60000000) {
            // way too long for us to drift over; do a step adjustment:
            gcs().send_text(MAV_SEVERITY_INFO, "RTC: Step-adjust: %i", delta_us);
            hal.util->set_system_clock(gps_timestamp);
            goto adjusted;
        }
        uint64_t adjustment_us;
        if (delta_us > 0) {
            // we don't want system time to go backwards.  Since this
            // is returned in milliseconds but set in microseconds
            // we'll trim microseconds but never enough that
            // milliseconds goes backwards
            adjustment_us = -delta_us % 1000;
        } else {
            adjustment_us = delta_us;
            if (adjustment_us > 100) {
                adjustment_us = 100;
            }
        }

        gcs().send_text(MAV_SEVERITY_INFO, "RTC: Drft: %i (rtc=%u gps=%u)", adjustment_us, current_rtc_ms*1000, gps_timestamp);
        gcs().send_text(MAV_SEVERITY_INFO, "RTC: Drft: %i (delta=%i)", adjustment_us, delta_us);
        hal.util->set_system_clock(gps_timestamp-adjustment_us);

    adjusted:
        // update signing timestamp; potential bug here due to leap seconds
        GCS_MAVLINK::update_signing_timestamp(gps_timestamp);
    out:
        return;
    }
}
