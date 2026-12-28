#pragma once

#include <ferrari_vehicle/msg/vehicle_status.h>

#include "network/network.hpp"
#include "network/virtuals/publisher.hpp"

class PublisherStatus : public IPublisher
{
public:
    PublisherStatus(const volatile uint32_t &impact_count, const volatile float &last_impact_g, float rate_hz = 10.0f)
        : impact_count_(impact_count), last_impact_g_(last_impact_g)
    {
        publish_interval_ms_ = (unsigned long)(1000.0f / rate_hz);

        memset(&status_msg_, 0, sizeof(ferrari_vehicle__msg__VehicleStatus));

        status_msg_.header.frame_id.data = (char *)"base_link";
        status_msg_.header.frame_id.size = strlen("base_link");
        status_msg_.header.frame_id.capacity = status_msg_.header.frame_id.size + 1;
    }

    void init(rcl_node_t *node) override
    {
        RCCHECK(rclc_publisher_init_best_effort(
            getPublisher(),
            node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(ferrari_vehicle, msg, VehicleStatus),
            "/vehicle/status"));
    }

    void publish() override
    {
        unsigned long current_time = millis();
        if (current_time - last_publish_time_ < publish_interval_ms_)
        {
            return;
        }

        last_publish_time_ = current_time;

        int64_t time_ms = rmw_uros_epoch_millis();
        status_msg_.header.stamp.sec = time_ms / 1000;
        status_msg_.header.stamp.nanosec = (time_ms % 1000) * 1000000;

        status_msg_.armed = Network::getVehicle()->isArmed();
        status_msg_.impact_count = impact_count_;
        status_msg_.last_impact_g = last_impact_g_;

        RCCHECK(rcl_publish(getPublisher(), &status_msg_, NULL));
    }

private:
    const volatile uint32_t &impact_count_;
    const volatile float &last_impact_g_;
    unsigned long last_publish_time_ = 0;
    unsigned long publish_interval_ms_;
    ferrari_vehicle__msg__VehicleStatus status_msg_;
};
