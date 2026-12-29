#pragma once

#include <std_srvs/srv/set_bool.h>

#include "network/network.hpp"
#include "network/virtuals/service.hpp"

class ServiceSetActuators : public IService
{
public:
    ServiceSetActuators() = default;

    void init(rcl_node_t *node, rclc_executor_t *executor) override
    {
        RCCHECK(rclc_service_init_default(
            &service_,
            node,
            ROSIDL_GET_SRV_TYPE_SUPPORT(std_srvs, srv, SetBool),
            "/vehicle/set_actuators"));

        RCCHECK(rclc_executor_add_service_with_context(
            executor,
            &service_,
            &req_,
            &resp_,
            &ServiceSetActuators::callback,
            (void *)this));
    }

private:
    std_srvs__srv__SetBool_Request req_;
    std_srvs__srv__SetBool_Response resp_;

    static void callback(const void *req, void *resp, void *context)
    {
        const std_srvs__srv__SetBool_Request *request = (const std_srvs__srv__SetBool_Request *)req;
        std_srvs__srv__SetBool_Response *response = (std_srvs__srv__SetBool_Response *)resp;

        vehicle::interfaces::Vehicle *vehicle = Network::getVehicle();

        if (request->data)
        {
            response->success = vehicle->isArmed() || vehicle->arm();
            response->message.data = (char *)(response->success ? "Vehicle armed" : "Arming failed");
        }
        else
        {
            response->success = !vehicle->isArmed() || vehicle->disarm();
            response->message.data = (char *)(response->success ? "Vehicle disarmed" : "Disarming failed");
        }

        response->message.size = strlen(response->message.data);
    }
};
