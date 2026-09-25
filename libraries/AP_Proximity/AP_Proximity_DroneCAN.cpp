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

#include "AP_Proximity_DroneCAN.h"

#if AP_PROXIMITY_DRONECAN_ENABLED

#include <AP_HAL/AP_HAL.h>
#include <AP_CANManager/AP_CANManager.h>
#include <AP_DroneCAN/AP_DroneCAN.h>
#include <AP_BoardConfig/AP_BoardConfig.h>
#include <GCS_MAVLink/GCS.h>

extern const AP_HAL::HAL& hal;


ObjectBuffer_TS<AP_Proximity_DroneCAN::ObstacleItem> AP_Proximity_DroneCAN::items(50);

#define PROXIMITY_TIMEOUT_MS    500 // distance messages must arrive within this many milliseconds


//links the Proximity DroneCAN message to this backend
bool AP_Proximity_DroneCAN::subscribe_msgs(AP_DroneCAN* ap_dronecan)
{
    const auto driver_index = ap_dronecan->get_driver_index();

    if (Canard::allocate_sub_arg_callback(ap_dronecan, &handle_measurement, driver_index) == nullptr) {
        return false;
    }
    if (Canard::allocate_sub_arg_callback(ap_dronecan, &handle_sector_scan, driver_index) == nullptr) {
        return false;
    }
    if (Canard::allocate_sub_arg_callback(ap_dronecan, &handle_point_cloud, driver_index) == nullptr) {
        return false;
    }
    return true;
}

//Method to find the backend relating to the node id
AP_Proximity_DroneCAN* AP_Proximity_DroneCAN::get_dronecan_backend(AP_DroneCAN* ap_dronecan, uint8_t node_id, uint8_t address, bool create_new)
{
    if (ap_dronecan == nullptr) {
        return nullptr;
    }

    AP_Proximity *prx = AP::proximity();
    if (prx == nullptr) {
        return nullptr;
    }

    AP_Proximity_DroneCAN* driver = nullptr;
    //Scan through the proximity type params to find DroneCAN with matching address.
    for (uint8_t i = 0; i < AP_PROXIMITY_MAX_INSTANCES; i++) {
        if ((AP_Proximity::Type)prx->params[i].type.get() == AP_Proximity::Type::DroneCAN &&
            prx->params[i].address == address) {
            driver = (AP_Proximity_DroneCAN*)prx->drivers[i];
        }
        //Double check if the driver was initialised as DroneCAN Type
        if (driver != nullptr && (driver->_backend_type == AP_Proximity::Type::DroneCAN)) {
            if (driver->_ap_dronecan == ap_dronecan &&
                driver->_node_id == node_id) {
                return driver;
            } else {
                //we found a possible duplicate addressed sensor
                //we return nothing in such scenario
                return nullptr;
            }
        }
    }

    if (create_new) {
        for (uint8_t i = 0; i < AP_PROXIMITY_MAX_INSTANCES; i++) {
            if ((AP_Proximity::Type)prx->params[i].type.get() == AP_Proximity::Type::DroneCAN &&
                prx->params[i].address == address) {
                WITH_SEMAPHORE(prx->detect_sem);
                if (prx->drivers[i] != nullptr) {
                    //we probably initialised this driver as something else, reboot is required for setting
                    //it up as DroneCAN type
                    return nullptr;
                }
                prx->drivers[i] = NEW_NOTHROW AP_Proximity_DroneCAN(*prx, prx->state[i], prx->params[i]);
                driver = (AP_Proximity_DroneCAN*)prx->drivers[i];
                if (driver == nullptr) {
                    break;
                }
                GCS_SEND_TEXT(MAV_SEVERITY_INFO, "Prx[%u]: added DroneCAN node %u addr %u",
                                unsigned(i), unsigned(node_id), unsigned(address));

                if (is_zero(prx->params[i].max_m) && is_zero(prx->params[i].min_m)) {
                    // GCS reporting will be incorrect if min/max are not set
                    GCS_SEND_TEXT(MAV_SEVERITY_CRITICAL, "Configure PRX%u_MIN and PRX%u_MAX",
                                unsigned(i), unsigned(i));
                }
                //Assign node id and respective dronecan driver, for identification
                if (driver->_ap_dronecan == nullptr) {
                    driver->_ap_dronecan = ap_dronecan;
                    driver->_node_id = node_id;
                    break;
                }
            }
        }
    }

    return driver;
}


// update the state of the sensor
void AP_Proximity_DroneCAN::update(void)
{
    // check for timeout and set health status
    if ((_last_update_ms == 0 || (AP_HAL::millis() - _last_update_ms > PROXIMITY_TIMEOUT_MS))) {
        set_status(AP_Proximity::Status::NoData);
    } else {
        set_status(_status);
    }

    WITH_SEMAPHORE(_sem);

    if (_sector_scan_pending) {
        _sector_scan_pending = false;
        if (_status == AP_Proximity::Status::Good) {
            update_from_sector_scan(_sector_scan);
        }
    }

    if (_point_cloud_pending) {
        _point_cloud_pending = false;
        if (_status == AP_Proximity::Status::Good) {
            update_from_point_cloud(_scan_points, _scan_point_count);
        }
    }

    if (_status == AP_Proximity::Status::Good) {
        ObstacleItem object_item;
        while (items.pop(object_item)) {
            const AP_Proximity_Boundary_3D::Face face = frontend.boundary.get_face(object_item.pitch_deg, object_item.yaw_deg);
            if (!is_zero(object_item.distance_m) && !ignore_reading(object_item.pitch_deg, object_item.yaw_deg, object_item.distance_m, false)) {
                // update boundary used for avoidance
                frontend.boundary.set_face_attributes(face, object_item.pitch_deg, object_item.yaw_deg, object_item.distance_m, state.instance);
                // update OA database
                database_push(object_item.pitch_deg, object_item.yaw_deg, object_item.distance_m);
            }
        }
    }
}

// get maximum and minimum distances (in meters)
float AP_Proximity_DroneCAN::distance_max_m() const
{
    if (is_zero(params.max_m)) {
        if (is_positive(_sensor_distance_max_m)) {
            // use the range the sensor tells us it has
            return _sensor_distance_max_m;
        }
        // GCS will not report correct correct value if max isn't set properly
        // This is a arbitrary value to prevent the above issue
        return 100.0f;
    }
    return params.max_m;
}

float AP_Proximity_DroneCAN::distance_min_m() const
{
    if (is_zero(params.min_m)) {
        return _sensor_distance_min_m;
    }
    return params.min_m;
}

// true if a reading is out of the sensor's range
bool AP_Proximity_DroneCAN::reading_out_of_range(float distance_m) const
{
    if (!isfinite(distance_m) || !is_positive(distance_m)) {
        return true;
    }
    return distance_m < distance_min_m() || distance_m > distance_max_m();
}

// convert a sensor-frame point (x forward along the boresight, y
// right, z down) to a body-frame yaw and pitch in degrees.  pitch is
// positive up
void AP_Proximity_DroneCAN::sensor_point_to_body(const Vector3f &point_frd, float &yaw_deg, float &pitch_deg) const
{
    const float sensor_yaw_deg = degrees(atan2f(point_frd.y, point_frd.x));
    yaw_deg = correct_angle_for_orientation(sensor_yaw_deg);
    pitch_deg = degrees(atan2f(-point_frd.z, point_frd.xy().length()));
    if (params.orientation == 1) {
        // upside-down; up in the sensor frame is down in the body frame
        pitch_deg = -pitch_deg;
    }
}

// apply a SectorScan to the boundary.  Every zone is reported, so
// faces whose zones report no target are cleared
void AP_Proximity_DroneCAN::update_from_sector_scan(const dronecan_sensors_proximity_SectorScan &msg)
{
    Vector3f current_pos;
    Matrix3f body_to_ned;
    // use the point cloud for the object database if we have it, as
    // it is more precise than the zones
    const bool have_point_cloud = _last_point_cloud_ms != 0 &&
        AP_HAL::millis() - _last_point_cloud_ms < PROXIMITY_TIMEOUT_MS;
    const bool database_ready = !have_point_cloud && database_prepare_for_push(current_pos, body_to_ned);

    // closest target in each face of the middle layer, from the zones
    // whose centres fall in that face
    bool face_seen[PROXIMITY_NUM_SECTORS] {};
    float face_distance[PROXIMITY_NUM_SECTORS];
    float face_yaw[PROXIMITY_NUM_SECTORS];
    for (uint8_t i=0; i<PROXIMITY_NUM_SECTORS; i++) {
        face_distance[i] = FLT_MAX;
    }

    for (uint8_t i=0; i<msg.zones.len; i++) {
        const auto &zone = msg.zones.data[i];
        const float centre_deg = msg.first_zone_start_deg + (i + 0.5f) * msg.zone_width_deg;
        const float yaw_deg = correct_angle_for_orientation(centre_deg);
        const AP_Proximity_Boundary_3D::Face face = frontend.boundary.get_face(yaw_deg);
        if (!face.valid()) {
            continue;
        }
        face_seen[face.sector] = true;
        if (zone.target == DRONECAN_SENSORS_PROXIMITY_ZONE_TARGET_NONE) {
            continue;
        }
        if (reading_out_of_range(zone.range_m) || ignore_reading(yaw_deg, zone.range_m)) {
            continue;
        }
        if (zone.range_m < face_distance[face.sector]) {
            face_distance[face.sector] = zone.range_m;
            face_yaw[face.sector] = yaw_deg;
        }
        if (database_ready) {
            database_push(yaw_deg, zone.range_m, _last_update_ms, current_pos, body_to_ned);
        }
    }

    for (uint8_t sector=0; sector<PROXIMITY_NUM_SECTORS; sector++) {
        if (!face_seen[sector]) {
            continue;
        }
        const AP_Proximity_Boundary_3D::Face face{PROXIMITY_MIDDLE_LAYER, sector};
        if (face_distance[sector] < FLT_MAX) {
            frontend.boundary.set_face_attributes(face, face_yaw[sector], face_distance[sector], state.instance);
        } else {
            frontend.boundary.reset_face(face, state.instance);
        }
    }
}

// apply a complete PointCloud scan to the boundary and object database
void AP_Proximity_DroneCAN::update_from_point_cloud(const Vector3f *points, uint8_t count)
{
    Vector3f current_pos;
    Matrix3f body_to_ned;
    const bool database_ready = database_prepare_for_push(current_pos, body_to_ned);

    // if the sensor also sends SectorScan then that is used for the
    // boundary as it tells us which faces are clear
    const bool have_sector_scan = _last_sector_scan_ms != 0 &&
        AP_HAL::millis() - _last_sector_scan_ms < PROXIMITY_TIMEOUT_MS;

    _temp_boundary.reset();
    for (uint8_t i=0; i<count; i++) {
        const Vector3f &point = points[i];
        if (point.is_nan()) {
            continue;
        }
        const float distance_m = point.length();
        if (reading_out_of_range(distance_m)) {
            continue;
        }
        float yaw_deg, pitch_deg;
        sensor_point_to_body(point, yaw_deg, pitch_deg);
        if (ignore_reading(pitch_deg, yaw_deg, distance_m)) {
            continue;
        }
        if (!have_sector_scan) {
            const AP_Proximity_Boundary_3D::Face face = frontend.boundary.get_face(pitch_deg, yaw_deg);
            _temp_boundary.add_distance(face, pitch_deg, yaw_deg, distance_m);
        }
        if (database_ready) {
            database_push(yaw_deg, pitch_deg, distance_m, _last_update_ms, current_pos, body_to_ned);
        }
    }
    if (!have_sector_scan) {
        _temp_boundary.update_3D_boundary(state.instance, frontend.boundary);
    }
}

//Proximity message handler
void AP_Proximity_DroneCAN::handle_measurement(AP_DroneCAN *ap_dronecan, const CanardRxTransfer& transfer, const ardupilot_equipment_proximity_sensor_Proximity &msg)
{
    //fetch the matching DroneCAN driver, node id and sensor id backend instance
    AP_Proximity_DroneCAN* driver = get_dronecan_backend(ap_dronecan, transfer.source_node_id, msg.sensor_id, true);
    if (driver == nullptr) {
        return;
    }
    WITH_SEMAPHORE(driver->_sem);
    switch (msg.reading_type) {
        case ARDUPILOT_EQUIPMENT_PROXIMITY_SENSOR_PROXIMITY_READING_TYPE_GOOD: {
            //update the states in backend instance
            driver->_last_update_ms = AP_HAL::millis();
            driver->_status = AP_Proximity::Status::Good;
            const ObstacleItem item = {msg.yaw, msg.pitch, msg.distance};

            if (driver->items.space()) {
                // ignore reading if no place to put it in the queue
                driver->items.push(item);
            }
            break;
        }
        //Additional states supported by Proximity message
        case ARDUPILOT_EQUIPMENT_PROXIMITY_SENSOR_PROXIMITY_READING_TYPE_NOT_CONNECTED: {
            driver->_last_update_ms = AP_HAL::millis();
            driver->_status = AP_Proximity::Status::NotConnected;
            break;
        }
        case ARDUPILOT_EQUIPMENT_PROXIMITY_SENSOR_PROXIMITY_READING_TYPE_NO_DATA: {
            driver->_last_update_ms = AP_HAL::millis();
            driver->_status = AP_Proximity::Status::NoData;
            break;
        }
        default:
            break;
    }
}

// SectorScan message handler
void AP_Proximity_DroneCAN::handle_sector_scan(AP_DroneCAN *ap_dronecan, const CanardRxTransfer& transfer, const dronecan_sensors_proximity_SectorScan &msg)
{
    AP_Proximity_DroneCAN* driver = get_dronecan_backend(ap_dronecan, transfer.source_node_id, msg.sensor_id, true);
    if (driver == nullptr) {
        return;
    }
    WITH_SEMAPHORE(driver->_sem);
    const uint32_t now_ms = AP_HAL::millis();
    driver->_last_update_ms = now_ms;
    driver->_last_sector_scan_ms = now_ms;
    switch (msg.status) {
    case DRONECAN_SENSORS_PROXIMITY_SECTORSCAN_STATUS_OK:
        driver->_status = AP_Proximity::Status::Good;
        break;
    case DRONECAN_SENSORS_PROXIMITY_SECTORSCAN_STATUS_NO_DATA:
        driver->_status = AP_Proximity::Status::NoData;
        break;
    default:
        driver->_status = AP_Proximity::Status::NotConnected;
        break;
    }
    driver->_sensor_distance_min_m = msg.min_range_m;
    driver->_sensor_distance_max_m = msg.max_range_m;
    driver->_sector_scan = msg;
    driver->_sector_scan_pending = true;
}

// PointCloud message handler.  A scan may be split over several
// messages; it is only used once every message has arrived
void AP_Proximity_DroneCAN::handle_point_cloud(AP_DroneCAN *ap_dronecan, const CanardRxTransfer& transfer, const dronecan_sensors_proximity_PointCloud &msg)
{
    AP_Proximity_DroneCAN* driver = get_dronecan_backend(ap_dronecan, transfer.source_node_id, msg.sensor_id, true);
    if (driver == nullptr) {
        return;
    }
    if (msg.message_count == 0 || msg.message_index >= msg.message_count) {
        return;
    }
    WITH_SEMAPHORE(driver->_sem);
    auto &rx = driver->_rx_scan;
    if (msg.scan_id != rx.scan_id || msg.message_count != rx.message_count || rx.messages_received == 0) {
        // start of a new scan; any incomplete scan is discarded
        rx.scan_id = msg.scan_id;
        rx.message_count = msg.message_count;
        rx.messages_received = 0;
        rx.count = 0;
    }
    const uint16_t bit = 1U << msg.message_index;
    if (rx.messages_received & bit) {
        // duplicate
        return;
    }
    rx.messages_received |= bit;
    for (uint8_t i=0; i<msg.points.len && rx.count < MAX_SCAN_POINTS; i++) {
        const auto &p = msg.points.data[i];
        rx.points[rx.count++] = Vector3f{p.x_m, p.y_m, p.z_m};
    }
    if (rx.messages_received != (1U << rx.message_count) - 1) {
        // waiting for more of this scan
        return;
    }

    // scan complete
    memcpy(driver->_scan_points, rx.points, rx.count * sizeof(rx.points[0]));
    driver->_scan_point_count = rx.count;
    driver->_point_cloud_pending = true;
    rx.messages_received = 0;

    const uint32_t now_ms = AP_HAL::millis();
    driver->_last_update_ms = now_ms;
    driver->_last_point_cloud_ms = now_ms;
    if (now_ms - driver->_last_sector_scan_ms > PROXIMITY_TIMEOUT_MS) {
        // no SectorScan to tell us the sensor's status
        driver->_status = AP_Proximity::Status::Good;
    }
}

#endif // AP_PROXIMITY_DRONECAN_ENABLED
