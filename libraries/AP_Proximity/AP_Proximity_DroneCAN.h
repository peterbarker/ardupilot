#pragma once

#include "AP_Proximity_config.h"

#if AP_PROXIMITY_DRONECAN_ENABLED

#include "AP_Proximity_Backend.h"

#include <AP_DroneCAN/AP_DroneCAN.h>

class AP_Proximity_DroneCAN : public AP_Proximity_Backend
{
public:
    // constructor
    using AP_Proximity_Backend::AP_Proximity_Backend;

    // update state
    void update(void) override;

    // get maximum and minimum distances (in meters) of sensor
    float distance_max_m() const override;
    float distance_min_m() const override;

    static AP_Proximity_DroneCAN* get_dronecan_backend(AP_DroneCAN* ap_dronecan, uint8_t node_id, uint8_t address, bool create_new);

    static bool subscribe_msgs(AP_DroneCAN* ap_dronecan);

    static void handle_measurement(AP_DroneCAN *ap_dronecan, const CanardRxTransfer& transfer, const ardupilot_equipment_proximity_sensor_Proximity &msg);
    static void handle_sector_scan(AP_DroneCAN *ap_dronecan, const CanardRxTransfer& transfer, const dronecan_sensors_proximity_SectorScan &msg);
    static void handle_point_cloud(AP_DroneCAN *ap_dronecan, const CanardRxTransfer& transfer, const dronecan_sensors_proximity_PointCloud &msg);

private:

    // apply the latest SectorScan to the boundary
    void update_from_sector_scan(const dronecan_sensors_proximity_SectorScan &msg);

    // apply a complete PointCloud scan to the boundary
    void update_from_point_cloud(const Vector3f *points, uint8_t count);

    // convert a sensor-frame angle to a body-frame yaw, and a
    // sensor-frame point to body-frame yaw and pitch, applying the
    // PRXn_ORIENT and PRXn_YAW_CORR parameters
    void sensor_point_to_body(const Vector3f &point_frd, float &yaw_deg, float &pitch_deg) const;

    // true if a reading is out of the sensor's range or should be ignored
    bool reading_out_of_range(float distance_m) const;

    uint32_t _last_update_ms;   // system time of last message received

    AP_DroneCAN* _ap_dronecan;
    uint8_t _node_id;

    struct ObstacleItem {
        float yaw_deg;
        float pitch_deg;
        float distance_m;
    };

    static ObjectBuffer_TS<ObstacleItem> items;

    AP_Proximity::Status _status;

    // min and max range as reported by the sensor in SectorScan messages
    float _sensor_distance_min_m;
    float _sensor_distance_max_m;

    // latest SectorScan, waiting to be applied in update()
    dronecan_sensors_proximity_SectorScan _sector_scan;
    bool _sector_scan_pending;
    uint32_t _last_sector_scan_ms;

    // PointCloud scans may span several messages.  Points are
    // accumulated in _rx_points until the scan is complete, then
    // copied to _scan_points for update() to apply
    static const uint8_t MAX_SCAN_POINTS = 64;
    struct {
        Vector3f points[MAX_SCAN_POINTS];
        uint8_t count;
        uint8_t scan_id;
        uint8_t message_count;
        uint16_t messages_received;  // bitmask of message_index values received
    } _rx_scan;
    Vector3f _scan_points[MAX_SCAN_POINTS];
    uint8_t _scan_point_count;
    bool _point_cloud_pending;
    uint32_t _last_point_cloud_ms;

    // temporary boundary used when building a boundary from a point cloud
    AP_Proximity_Temp_Boundary _temp_boundary;
};

#endif // AP_PROXIMITY_DRONECAN_ENABLED
