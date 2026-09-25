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
  Simulated DroneCAN obstacle radar; see SIM_DroneCAN_ProximityRadar.h
*/

#include "SIM_DroneCAN_ProximityRadar.h"

#if AP_SIM_DRONECAN_PROXIMITY_RADAR_ENABLED

#include "SITL.h"

#include <AP_HAL_SITL/CAN_Multicast.h>
#include <AP_Terrain/AP_Terrain.h>
#include <dronecan_msgs.h>

using namespace SITL;

// user settable parameters
const AP_Param::GroupInfo DroneCANProximityRadar::var_info[] = {

    // @Param: ENABLE
    // @DisplayName: Simulated DroneCAN radar enable
    // @Description: Enable a simulated obstacle radar which is a DroneCAN node on the simulated CAN bus
    // @Values: 0:Disabled,1:Enabled
    // @User: Advanced
    AP_GROUPINFO_FLAGS("ENABLE", 1, DroneCANProximityRadar, enable, 0, AP_PARAM_FLAG_ENABLE),

    // @Param: BUS
    // @DisplayName: Simulated DroneCAN radar CAN bus
    // @Description: Simulated CAN bus the radar is attached to
    // @Range: 1 2
    // @User: Advanced
    AP_GROUPINFO("BUS", 2, DroneCANProximityRadar, bus, 1),

    // @Param: NODE
    // @DisplayName: Simulated DroneCAN radar node ID
    // @Description: DroneCAN node ID of the simulated radar
    // @Range: 1 125
    // @User: Advanced
    AP_GROUPINFO("NODE", 3, DroneCANProximityRadar, node_id, 100),

    // @Param: ID
    // @DisplayName: Simulated DroneCAN radar sensor ID
    // @Description: sensor_id sent by the simulated radar.  The autopilot's PRXn_ADDR must match this
    // @Range: 0 255
    // @User: Advanced
    AP_GROUPINFO("ID", 4, DroneCANProximityRadar, sensor_id, 0),

    // @Param: ORIENT
    // @DisplayName: Simulated DroneCAN radar orientation
    // @Description: Mounting orientation of the simulated radar
    // @Values: 0:Forward, 1:Forward-Right, 2:Right, 3:Back-Right, 4:Back, 5:Back-Left, 6:Left, 7:Forward-Left
    // @User: Advanced
    AP_GROUPINFO("ORIENT", 5, DroneCANProximityRadar, orientation, 0),

    // @Param: RATE
    // @DisplayName: Simulated DroneCAN radar rate
    // @Description: Rate at which the simulated radar scans
    // @Units: Hz
    // @Range: 1 50
    // @User: Advanced
    AP_GROUPINFO("RATE", 6, DroneCANProximityRadar, rate_hz, 10),

    // @Param: RNG_MIN
    // @DisplayName: Simulated DroneCAN radar minimum range
    // @Description: Minimum range of the simulated radar
    // @Units: m
    // @User: Advanced
    AP_GROUPINFO("RNG_MIN", 7, DroneCANProximityRadar, range_min_m, 1),

    // @Param: RNG_MAX
    // @DisplayName: Simulated DroneCAN radar maximum range
    // @Description: Maximum range of the simulated radar
    // @Units: m
    // @User: Advanced
    AP_GROUPINFO("RNG_MAX", 8, DroneCANProximityRadar, range_max_m, 50),

    // @Param: HFOV
    // @DisplayName: Simulated DroneCAN radar horizontal field of view
    // @Description: Horizontal field of view of the simulated radar, centred on its boresight
    // @Units: deg
    // @Range: 10 180
    // @User: Advanced
    AP_GROUPINFO("HFOV", 9, DroneCANProximityRadar, hfov_deg, 120),

    // @Param: VFOV
    // @DisplayName: Simulated DroneCAN radar vertical field of view
    // @Description: Vertical field of view of the simulated radar, centred on its boresight
    // @Units: deg
    // @Range: 1 90
    // @User: Advanced
    AP_GROUPINFO("VFOV", 10, DroneCANProximityRadar, vfov_deg, 20),

    // @Param: ZONES
    // @DisplayName: Simulated DroneCAN radar zones
    // @Description: Number of zones the simulated radar divides its horizontal field of view into for SectorScan messages
    // @Range: 1 16
    // @User: Advanced
    AP_GROUPINFO("ZONES", 11, DroneCANProximityRadar, num_zones, 6),

    // @Param: MSGS
    // @DisplayName: Simulated DroneCAN radar messages
    // @Description: Messages sent by the simulated radar
    // @Bitmask: 0:SectorScan,1:PointCloud
    // @User: Advanced
    AP_GROUPINFO("MSGS", 12, DroneCANProximityRadar, messages, 3),

    AP_GROUPEND
};

DroneCANProximityRadar::DroneCANProximityRadar()
{
    AP_Param::setup_object_defaults(this, var_info);
}

/*
  scanning
 */

const DroneCANProximityRadar::Hit &DroneCANProximityRadar::Column::nearest() const
{
    if (post_hit.type == HitType::NONE) {
        return terrain_hit;
    }
    if (terrain_hit.type == HitType::NONE) {
        return post_hit;
    }
    return post_hit.range_m <= terrain_hit.range_m ? post_hit : terrain_hit;
}

// ground height at a north/east offset from the sensor.  This matches
// the ground the simulated vehicle lands on: home altitude plus the
// terrain height difference from home
bool DroneCANProximityRadar::ground_height_amsl(const Vector2f &ne, float &amsl) const
{
#if AP_TERRAIN_AVAILABLE
    AP_Terrain *terrain = AP::terrain();
    const auto *sitl = AP::sitl();
    if (terrain != nullptr && sitl != nullptr && sitl->terrain_enable) {
        Location loc = sensor_loc;
        loc.offset(ne.x, ne.y);
        float h, h_home;
        if (terrain->height_amsl(loc, h, false) &&
            terrain->height_amsl(sitl->state.home, h_home, false)) {
            amsl = fallback_ground_amsl + (h - h_home);
            return true;
        }
    }
#endif
    amsl = fallback_ground_amsl;
    return false;
}

// radial velocity of a stationary object at pos_ned relative to the
// sensor, positive when moving away
float DroneCANProximityRadar::radial_velocity(const Vector3f &pos_ned) const
{
    const float range = pos_ned.length();
    if (!is_positive(range)) {
        return 0;
    }
    return -(velocity_ned * pos_ned) / range;
}

// build the list of posts which could be within range
void DroneCANProximityRadar::find_nearby_posts()
{
    const auto *sitl = AP::sitl();
    num_nearby_posts = 0;
    const float max_dist = range_max_m + SIM::post_radius_m;
    for (uint16_t i=0; i<SIM::num_posts && num_nearby_posts < MAX_NEARBY_POSTS; i++) {
        const Location post = sitl->get_post_location(i);
        const Vector2f ne = sensor_loc.get_distance_NE(post);
        if (ne.length() > max_dist) {
            continue;
        }
        NearbyPost &np = nearby_posts[num_nearby_posts++];
        np.index = i;
        np.ne = ne;
        ground_height_amsl(ne, np.ground_amsl);
    }
}

// find the nearest post and terrain returns in one azimuth column
void DroneCANProximityRadar::scan_column(Column &column) const
{
    column.post_hit.type = HitType::NONE;
    column.terrain_hit.type = HitType::NONE;

    // direction of the middle of the column in earth frame
    const float az = radians(column.azimuth_deg);
    const Vector3f dir_ned = sensor_to_ned * Vector3f{cosf(az), sinf(az), 0};
    const float horizontal = dir_ned.xy().length();
    if (horizontal < 0.01) {
        // column is pointing straight up or down
        return;
    }
    const Vector2f u = dir_ned.xy() / horizontal;
    const float elev_mid = atan2f(-dir_ned.z, horizontal);
    const float half_vfov = radians(vfov_deg * 0.5);
    const float elev_low = elev_mid - half_vfov;
    const float elev_high = elev_mid + half_vfov;
    const float r = SIM::post_radius_m;

    // posts are vertical cylinders from the ground upwards.  The
    // nearest point of a post within the beam is on its front edge,
    // at the elevation closest to horizontal which is inside the beam
    // and above the ground
    float horizontal_limit = range_max_m;
    for (uint8_t i=0; i<num_nearby_posts; i++) {
        const NearbyPost &post = nearby_posts[i];
        const float t = post.ne * u;
        if (t <= 0) {
            continue;
        }
        const float d2 = post.ne.length_squared() - t*t;
        if (d2 > r*r) {
            continue;
        }
        const float th = t - sqrtf(r*r - d2);
        if (th <= 0) {
            // we are inside the post
            continue;
        }
        const float elev_ground = atan2f(post.ground_amsl - sensor_amsl, th);
        const float lowest = MAX(elev_low, elev_ground);
        if (lowest > elev_high) {
            continue;
        }
        const float elev = constrain_float(0, lowest, elev_high);
        const float range = th / cosf(elev);
        if (range > range_max_m) {
            continue;
        }
        if (column.post_hit.type == HitType::NONE || range < column.post_hit.range_m) {
            column.post_hit.type = HitType::POST;
            column.post_hit.post = post.index;
            column.post_hit.range_m = range;
            column.post_hit.pos_ned = Vector3f{u.x*th, u.y*th, -th*tanf(elev)};
            horizontal_limit = th;
        }
    }

    // march outwards over the terrain to find where it first rises
    // into the bottom of the beam.  Posts are infinitely tall so
    // nothing behind a post is visible
    const float step = 1.0;
    for (float d = step; d <= horizontal_limit; d += step) {
        float ground_amsl;
        ground_height_amsl(u * d, ground_amsl);
        const float dz = ground_amsl - sensor_amsl;
        if (atan2f(dz, d) < elev_low) {
            continue;
        }
        const float range = norm(d, dz);
        if (range <= range_max_m) {
            column.terrain_hit.type = HitType::TERRAIN;
            column.terrain_hit.range_m = range;
            column.terrain_hit.pos_ned = Vector3f{u.x*d, u.y*d, -dz};
        }
        break;
    }
}

void DroneCANProximityRadar::scan(const struct sitl_fdm &state)
{
    sensor_loc = Location{int32_t(state.latitude * 1.0e7),
                          int32_t(state.longitude * 1.0e7),
                          int32_t(state.altitude * 100),
                          Location::AltFrame::ABSOLUTE};
    sensor_amsl = state.altitude;
    fallback_ground_amsl = state.home.alt * 0.01;
    velocity_ned = Vector3f{float(state.speedN), float(state.speedE), float(state.speedD)};

    Matrix3f body_to_ned;
    state.quaternion.rotation_matrix(body_to_ned);
    Matrix3f sensor_to_body;
    sensor_to_body.from_rotation(Rotation(orientation.get()));
    sensor_to_ned = body_to_ned * sensor_to_body;

    find_nearby_posts();

    // one column per degree of azimuth
    const float hfov = constrain_float(hfov_deg, 1, MAX_COLUMNS-1);
    num_columns = uint8_t(hfov) + 1;
    const float column_width = hfov / (num_columns - 1);
    for (uint8_t i=0; i<num_columns; i++) {
        Column &column = columns[i];
        column.azimuth_deg = -hfov * 0.5 + i * column_width;
        scan_column(column);
    }
}

/*
  publishing
 */

void DroneCANProximityRadar::send_sector_scan()
{
    dronecan_sensors_proximity_SectorScan msg {};
    msg.timestamp.usec = AP_HAL::micros64();
    msg.sensor_id = sensor_id;
    msg.status = DRONECAN_SENSORS_PROXIMITY_SECTORSCAN_STATUS_OK;
    const float hfov = (num_columns - 1);
    uint8_t nzones = ARRAY_SIZE(msg.zones.data);
    if (num_zones > 0 && num_zones < nzones) {
        nzones = num_zones;
    }
    msg.first_zone_start_deg = -hfov * 0.5;
    msg.zone_width_deg = hfov / nzones;
    msg.min_range_m = range_min_m;
    msg.max_range_m = range_max_m;
    msg.zones.len = nzones;

    for (uint8_t z=0; z<nzones; z++) {
        auto &zone = msg.zones.data[z];
        zone.target = DRONECAN_SENSORS_PROXIMITY_ZONE_TARGET_NONE;
        zone.range_m = 0;
        zone.radial_velocity_m_s = nanf("");
        const Hit *nearest = nullptr;
        for (uint8_t i=0; i<num_columns; i++) {
            const Column &column = columns[i];
            const float offset = column.azimuth_deg - msg.first_zone_start_deg;
            const uint8_t column_zone = MIN(uint8_t(offset / msg.zone_width_deg), nzones-1);
            if (column_zone != z) {
                continue;
            }
            const Hit &hit = column.nearest();
            if (hit.type == HitType::NONE || hit.range_m < range_min_m) {
                continue;
            }
            if (nearest == nullptr || hit.range_m < nearest->range_m) {
                nearest = &hit;
            }
        }
        if (nearest == nullptr) {
            continue;
        }
        const float vel = radial_velocity(nearest->pos_ned);
        zone.range_m = nearest->range_m;
        zone.radial_velocity_m_s = vel;
        if (vel < -0.2) {
            zone.target = DRONECAN_SENSORS_PROXIMITY_ZONE_TARGET_APPROACHING;
        } else if (vel > 0.2) {
            zone.target = DRONECAN_SENSORS_PROXIMITY_ZONE_TARGET_RECEDING;
        } else {
            zone.target = DRONECAN_SENSORS_PROXIMITY_ZONE_TARGET_STATIC;
        }
    }

    uint8_t buffer[DRONECAN_SENSORS_PROXIMITY_SECTORSCAN_MAX_SIZE];
    const uint16_t len = dronecan_sensors_proximity_SectorScan_encode(&msg, buffer
#if CANARD_ENABLE_TAO_OPTION
                                                                      , true
#endif
        );
    broadcast(DRONECAN_SENSORS_PROXIMITY_SECTORSCAN_SIGNATURE,
              DRONECAN_SENSORS_PROXIMITY_SECTORSCAN_ID,
              sector_scan_transfer_id, buffer, len);
}

void DroneCANProximityRadar::send_point_cloud()
{
    // one point for each post seen, at its nearest point
    const Hit *hits[MAX_POINTS];
    uint8_t num_hits = 0;
    for (uint8_t i=0; i<num_columns; i++) {
        const Hit &hit = columns[i].post_hit;
        if (hit.type == HitType::NONE || hit.range_m < range_min_m) {
            continue;
        }
        bool found = false;
        for (uint8_t j=0; j<num_hits; j++) {
            if (hits[j]->post == hit.post) {
                if (hit.range_m < hits[j]->range_m) {
                    hits[j] = &hit;
                }
                found = true;
                break;
            }
        }
        if (!found && num_hits < MAX_POINTS) {
            hits[num_hits++] = &hit;
        }
    }

    // and terrain returns, thinned out to fill the remaining space
    uint8_t num_terrain = 0;
    for (uint8_t i=0; i<num_columns; i++) {
        const Hit &hit = columns[i].terrain_hit;
        if (hit.type != HitType::NONE && hit.range_m >= range_min_m) {
            num_terrain++;
        }
    }
    const uint8_t space = MAX_POINTS - num_hits;
    if (num_terrain > 0 && space > 0) {
        const uint8_t stride = (num_terrain + space - 1) / space;
        uint8_t n = 0;
        for (uint8_t i=0; i<num_columns && num_hits < MAX_POINTS; i++) {
            const Hit &hit = columns[i].terrain_hit;
            if (hit.type == HitType::NONE || hit.range_m < range_min_m) {
                continue;
            }
            if (n++ % stride == 0) {
                hits[num_hits++] = &hit;
            }
        }
    }

    // send the points in sensor frame, split over as many messages as needed
    const Matrix3f ned_to_sensor = sensor_to_ned.transposed();
    dronecan_sensors_proximity_PointCloud msg {};
    const uint8_t per_message = ARRAY_SIZE(msg.points.data);
    const uint8_t message_count = MAX(1, (num_hits + per_message - 1) / per_message);
    const uint64_t now_us = AP_HAL::micros64();
    scan_id++;
    for (uint8_t m=0; m<message_count; m++) {
        msg.timestamp.usec = now_us;
        msg.sensor_id = sensor_id;
        msg.scan_id = scan_id;
        msg.message_index = m;
        msg.message_count = message_count;
        msg.points.len = 0;
        for (uint8_t i=m*per_message; i<num_hits && msg.points.len < per_message; i++) {
            const Vector3f p = ned_to_sensor * hits[i]->pos_ned;
            auto &point = msg.points.data[msg.points.len++];
            point.x_m = p.x;
            point.y_m = p.y;
            point.z_m = p.z;
            point.radial_velocity_m_s = radial_velocity(hits[i]->pos_ned);
        }
        uint8_t buffer[DRONECAN_SENSORS_PROXIMITY_POINTCLOUD_MAX_SIZE];
        const uint16_t len = dronecan_sensors_proximity_PointCloud_encode(&msg, buffer
#if CANARD_ENABLE_TAO_OPTION
                                                                          , true
#endif
            );
        broadcast(DRONECAN_SENSORS_PROXIMITY_POINTCLOUD_SIGNATURE,
                  DRONECAN_SENSORS_PROXIMITY_POINTCLOUD_ID,
                  point_cloud_transfer_id, buffer, len);
    }
}

void DroneCANProximityRadar::send_node_status()
{
    uavcan_protocol_NodeStatus msg {};
    msg.uptime_sec = (AP_HAL::micros64() - start_us) / 1000000U;
    msg.health = UAVCAN_PROTOCOL_NODESTATUS_HEALTH_OK;
    msg.mode = UAVCAN_PROTOCOL_NODESTATUS_MODE_OPERATIONAL;
    uint8_t buffer[UAVCAN_PROTOCOL_NODESTATUS_MAX_SIZE];
    const uint16_t len = uavcan_protocol_NodeStatus_encode(&msg, buffer
#if CANARD_ENABLE_TAO_OPTION
                                                           , true
#endif
        );
    broadcast(UAVCAN_PROTOCOL_NODESTATUS_SIGNATURE,
              UAVCAN_PROTOCOL_NODESTATUS_ID,
              node_status_transfer_id, buffer, len);
}

void DroneCANProximityRadar::broadcast(uint64_t signature, uint16_t id, uint8_t &transfer_id, const uint8_t *payload, uint16_t len)
{
    CanardTxTransfer tx;
    canardInitTxTransfer(&tx);
    tx.transfer_type = CanardTransferTypeBroadcast;
    tx.data_type_signature = signature;
    tx.data_type_id = id;
    tx.inout_transfer_id = &transfer_id;
    tx.priority = CANARD_TRANSFER_PRIORITY_MEDIUM;
    tx.payload = payload;
    tx.payload_len = len;
#if CANARD_ENABLE_DEADLINE
    tx.deadline_usec = AP_HAL::micros64() + 100000;
#endif
#if CANARD_MULTI_IFACE
    tx.iface_mask = 1;
#endif
    canardBroadcastObj(&canard, &tx);
    flush_tx();
}

// send everything in the canard transmit queue
void DroneCANProximityRadar::flush_tx()
{
    const CanardCANFrame *frame;
    while ((frame = canardPeekTxQueue(&canard)) != nullptr) {
#if CANARD_ENABLE_CANFD
        const bool canfd = frame->canfd;
#else
        const bool canfd = false;
#endif
        const AP_HAL::CANFrame out(frame->id, frame->data, frame->data_len, canfd);
        transport->send(out);
        canardPopTxQueue(&canard);
    }
}

bool DroneCANProximityRadar::should_accept_transfer(const CanardInstance* ins, uint64_t* out_data_type_signature,
                                                    uint16_t data_type_id, CanardTransferType transfer_type,
                                                    uint8_t source_node_id)
{
    if (transfer_type == CanardTransferTypeRequest && data_type_id == UAVCAN_PROTOCOL_GETNODEINFO_ID) {
        *out_data_type_signature = UAVCAN_PROTOCOL_GETNODEINFO_SIGNATURE;
        return true;
    }
    return false;
}

void DroneCANProximityRadar::on_transfer_reception(CanardInstance* ins, CanardRxTransfer* transfer)
{
    auto *radar = (DroneCANProximityRadar *)canardGetUserReference(ins);
    if (transfer->transfer_type == CanardTransferTypeRequest &&
        transfer->data_type_id == UAVCAN_PROTOCOL_GETNODEINFO_ID) {
        radar->handle_get_node_info(*transfer);
    }
}

void DroneCANProximityRadar::handle_get_node_info(CanardRxTransfer &transfer)
{
    uavcan_protocol_GetNodeInfoResponse msg {};
    msg.status.uptime_sec = (AP_HAL::micros64() - start_us) / 1000000U;
    msg.status.health = UAVCAN_PROTOCOL_NODESTATUS_HEALTH_OK;
    msg.status.mode = UAVCAN_PROTOCOL_NODESTATUS_MODE_OPERATIONAL;
    msg.software_version.major = 1;
    msg.hardware_version.major = 1;
    // a unique ID which is stable for a given node ID
    memcpy(msg.hardware_version.unique_id, "SITL-PRX-RADAR", 14);
    msg.hardware_version.unique_id[15] = node_id;
    const char *name = "org.ardupilot.sitl.proximity_radar";
    msg.name.len = strlen(name);
    memcpy(msg.name.data, name, msg.name.len);

    uint8_t buffer[UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_MAX_SIZE];
    const uint16_t len = uavcan_protocol_GetNodeInfoResponse_encode(&msg, buffer
#if CANARD_ENABLE_TAO_OPTION
                                                                    , true
#endif
        );

    CanardTxTransfer tx;
    canardInitTxTransfer(&tx);
    tx.transfer_type = CanardTransferTypeResponse;
    tx.data_type_signature = UAVCAN_PROTOCOL_GETNODEINFO_SIGNATURE;
    tx.data_type_id = UAVCAN_PROTOCOL_GETNODEINFO_ID;
    tx.inout_transfer_id = &transfer.transfer_id;
    tx.priority = transfer.priority;
    tx.payload = buffer;
    tx.payload_len = len;
#if CANARD_ENABLE_DEADLINE
    tx.deadline_usec = AP_HAL::micros64() + 100000;
#endif
#if CANARD_MULTI_IFACE
    tx.iface_mask = 1;
#endif
    canardRequestOrRespondObj(&canard, transfer.source_node_id, &tx);
    flush_tx();
}

// process frames from the bus, answering GetNodeInfo requests
void DroneCANProximityRadar::handle_rx()
{
    AP_HAL::CANFrame frame;
    const uint64_t now_us = AP_HAL::micros64();
    while (transport->receive(frame)) {
        CanardCANFrame cf {};
        cf.id = frame.id;
        cf.data_len = AP_HAL::CANFrame::dlcToDataLength(frame.dlc);
        memcpy(cf.data, frame.data, MIN(cf.data_len, sizeof(cf.data)));
#if CANARD_ENABLE_CANFD
        cf.canfd = frame.isCanFDFrame();
#endif
        canardHandleRxFrame(&canard, &cf, now_us);
    }
    canardCleanupStaleTransfers(&canard, now_us);
}

bool DroneCANProximityRadar::init_can()
{
    transport = NEW_NOTHROW CAN_Multicast();
    if (transport == nullptr || !transport->init(constrain_int16(bus, 1, HAL_NUM_CAN_IFACES) - 1)) {
        return false;
    }
    canardInit(&canard, canard_memory, sizeof(canard_memory),
               on_transfer_reception, should_accept_transfer, this);
    canardSetLocalNodeID(&canard, constrain_int16(node_id, 1, 125));
    start_us = AP_HAL::micros64();
    return true;
}

void DroneCANProximityRadar::update(const struct sitl_fdm &state)
{
    if (!enable || init_failed) {
        return;
    }
    if (transport == nullptr) {
        if (!init_can()) {
            init_failed = true;
            ::fprintf(stderr, "SIM_RDR: failed to open simulated CAN bus %d\n", int(bus.get()));
            return;
        }
        ::fprintf(stderr, "SIM_RDR: radar is node %d on simulated CAN bus %d\n", int(node_id.get()), int(bus.get()));
    }

    // posts may be placed around home; make sure they can be displayed
    AP::sitl()->write_post_locations_file();

    handle_rx();

    const uint64_t now_us = AP_HAL::micros64();
    if (now_us - last_node_status_us >= 1000000U) {
        last_node_status_us = now_us;
        send_node_status();
    }

    const float rate = constrain_float(rate_hz, 1, 50);
    if (now_us - last_scan_us < uint64_t(1.0e6 / rate)) {
        return;
    }
    last_scan_us = now_us;

    scan(state);
    if (option_enabled(Messages::SECTOR_SCAN)) {
        send_sector_scan();
    }
    if (option_enabled(Messages::POINT_CLOUD)) {
        send_point_cloud();
    }
}

#endif  // AP_SIM_DRONECAN_PROXIMITY_RADAR_ENABLED
