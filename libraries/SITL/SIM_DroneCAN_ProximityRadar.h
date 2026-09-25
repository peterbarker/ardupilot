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
  Simulated obstacle radar which is a DroneCAN node on the simulated
  (multicast) CAN bus, publishing dronecan.sensors.proximity.SectorScan
  and dronecan.sensors.proximity.PointCloud.

  The radar sees the simulated posts and the terrain.  Rather than
  casting a ray per direction, the field of view is swept in
  azimuth columns; each column is tested analytically against the
  (infinitely tall) posts and the terrain is marched outward once to
  find where it first rises into the lower edge of the beam.

  Example setup:
    param set SIM_RDR_ENABLE 1
    param set CAN_P1_DRIVER 1
    param set CAN_D1_PROTOCOL 1
    param set PRX1_TYPE 14
    reboot
*/

#pragma once

#include "SIM_config.h"

#if AP_SIM_DRONECAN_PROXIMITY_RADAR_ENABLED

#include <AP_Param/AP_Param.h>
#include <AP_Math/AP_Math.h>
#include <AP_Common/Location.h>
#include <canard.h>

class CAN_Multicast;

namespace SITL {

class DroneCANProximityRadar {
public:
    DroneCANProximityRadar();

    void update(const struct sitl_fdm &state);

    static const struct AP_Param::GroupInfo var_info[];

private:

    AP_Int8 enable;
    AP_Int8 bus;
    AP_Int8 node_id;
    AP_Int8 sensor_id;
    AP_Int8 orientation;
    AP_Float rate_hz;
    AP_Float range_min_m;
    AP_Float range_max_m;
    AP_Float hfov_deg;
    AP_Float vfov_deg;
    AP_Int8 num_zones;
    AP_Int8 messages;

    enum class Messages : uint8_t {
        SECTOR_SCAN = (1U<<0),
        POINT_CLOUD = (1U<<1),
    };
    bool option_enabled(Messages m) const { return (uint8_t(messages.get()) & uint8_t(m)) != 0; }

    /*
      scanning
     */
    static const uint8_t MAX_COLUMNS = 181;  // one per degree of azimuth
    static const uint8_t MAX_POINTS = 64;
    static const uint8_t MAX_NEARBY_POSTS = 64;

    enum class HitType : uint8_t {
        NONE,
        POST,
        TERRAIN,
    };

    struct Hit {
        HitType type;
        uint16_t post;        // index of post which was hit
        float range_m;        // slant range from the sensor
        Vector3f pos_ned;     // position relative to the sensor
    };

    struct Column {
        float azimuth_deg;    // sensor frame
        Hit post_hit;
        Hit terrain_hit;
        const Hit &nearest() const;
    };

    struct NearbyPost {
        uint16_t index;
        Vector2f ne;          // relative to the sensor
        float ground_amsl;
    };

    Column columns[MAX_COLUMNS];
    uint8_t num_columns;

    NearbyPost nearby_posts[MAX_NEARBY_POSTS];
    uint8_t num_nearby_posts;

    // vehicle state for the current scan
    Location sensor_loc;
    float sensor_amsl;
    float fallback_ground_amsl;
    Matrix3f sensor_to_ned;
    Vector3f velocity_ned;

    void scan(const struct sitl_fdm &state);
    void find_nearby_posts();
    void scan_column(Column &column) const;
    bool ground_height_amsl(const Vector2f &ne, float &amsl) const;
    float radial_velocity(const Vector3f &pos_ned) const;

    /*
      publishing
     */
    void send_sector_scan();
    void send_point_cloud();
    void send_node_status();
    void broadcast(uint64_t signature, uint16_t id, uint8_t &transfer_id, const uint8_t *payload, uint16_t len);
    void flush_tx();
    void handle_rx();

    static bool should_accept_transfer(const CanardInstance* ins, uint64_t* out_data_type_signature,
                                       uint16_t data_type_id, CanardTransferType transfer_type,
                                       uint8_t source_node_id);
    static void on_transfer_reception(CanardInstance* ins, CanardRxTransfer* transfer);
    void handle_get_node_info(CanardRxTransfer &transfer);

    bool init_can();

    CAN_Multicast *transport;
    bool init_failed;
    CanardInstance canard;
    uint8_t canard_memory[8192];

    uint8_t sector_scan_transfer_id;
    uint8_t point_cloud_transfer_id;
    uint8_t node_status_transfer_id;
    uint8_t scan_id;

    uint64_t last_scan_us;
    uint64_t last_node_status_us;
    uint64_t start_us;
};

}  // namespace SITL

#endif  // AP_SIM_DRONECAN_PROXIMITY_RADAR_ENABLED
