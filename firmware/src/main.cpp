#include <Arduino.h>
#include <Wire.h>
#include <IntervalTimer.h>
#include <pid.hpp>

#include "vehicle/configs.hpp"
#include "vehicle/vehicle.hpp"
#include "vehicle/kinematics/ackermann.hpp"
#include "vehicle/actuators/steering.hpp"
#include "vehicle/actuators/propulsion.hpp"

#include "sensors/imu.hpp"
#include "sensors/encoder.hpp"

#include "network/network.hpp"
#include "network/subscribers/ackermann_cmd.hpp"
#include "network/services/toggle_arm_actuators.hpp"
#include "network/services/set_actuators.hpp"
#include "network/publishers/status.hpp"
#include "network/publishers/odom.hpp"
#include "network/publishers/imu.hpp"

#define CRASH_THRESHOLD powf(1.8, 2) // (1.8G)^2 Threshold for triggering a crash event
#define CONTROL_LOOP_IRQ_PRIORITY 208

// Vehicle
vehicle::Vehicle<vehicle::kinematics::Ackermann> ferrari;
vehicle::kinematics::Ackermann ackermann_kinematics;
vehicle::actuators::Steering actuator_steering(28);
vehicle::actuators::Propulsion actuator_propulsion(29, 30, 31, 32);
PID controller_angular_velocity(071.8f / 100.0f, 043.1f / 100.0f, 000.0f / 100.0f);
PID controller_angular_position(575.0f / 100.0f, 000.0f / 100.0f, 014.0f / 100.0f);

// Sensors
sensors::IMU imu(&Wire1);
sensors::Encoder encoder(&Wire2, 26);

// Network
Network &network = Network::getInstance();
SubscriberAckermannCmd sub_control_cmd;
ServiceToggleArmActuators srv_toggle_arm_actuators;
ServiceSetActuators srv_set_actuators;
PublisherOdom publisher_odometry(30.0f);
PublisherImu publisher_imu(imu, 50.0f);

// Hardware Timer
IntervalTimer control_loop_timer;

volatile uint32_t impact_count = 0;
volatile float last_impact_g = 0.0f;
PublisherStatus publisher_status(impact_count, last_impact_g, 10.0f);

void controlLoop();
void triggerControlLoop();

// Helper functions to shift the feedback from the rotary encoder to the center of the rear axle, given that the encoder is mounted on the left wheel.
float feedbackAngularVelocity();
float feedbackAngularPosition();

void setup()
{
    SerialUSB1.begin(115200); // Debugging serial port
    Wire1.begin();            // Required by IMU
    Wire2.begin();            // Required by Encoder

    // Vehicle setup
    actuator_propulsion.setControllerAngularVelocity(&controller_angular_velocity, feedbackAngularVelocity);
    actuator_propulsion.setControllerAngularPosition(&controller_angular_position, feedbackAngularPosition);
    ackermann_kinematics.bindActuators(actuator_steering, actuator_propulsion);
    ferrari.bindKinematics(&ackermann_kinematics);

    // Sensors setup
    imu.begin();
    imu.setAccelRange(MPU6050::AccelRange::G_2);
    imu.setGyroRange(MPU6050::GyroRange::DPS_250);
    imu.setDLPFBandwidth(MPU6050::DLPFBandwidth::HZ_260);
    imu.setGyroOffset({73, -7, 84});
    imu.setAccelOffset({-463, -59, 636});
    encoder.begin();
    encoder.setDirection(AS5600::Direction::COUNTER_CLOCKWISE);
    encoder.setZero();

    // Network setup
    network.addPublisher(publisher_odometry);
    network.addPublisher(publisher_imu);
    network.addPublisher(publisher_status);
    network.addSubscriber(sub_control_cmd);
    network.addService(srv_toggle_arm_actuators);
    network.addService(srv_set_actuators);
    network.bindVehicle(ferrari);
    network.configure(Serial1, 1000000, "ferrari_node", RCUTILS_LOG_SEVERITY_INFO);

    attachInterruptVector(IRQ_SOFTWARE, controlLoop);
    NVIC_SET_PRIORITY(IRQ_SOFTWARE, CONTROL_LOOP_IRQ_PRIORITY);
    NVIC_ENABLE_IRQ(IRQ_SOFTWARE);
    control_loop_timer.begin(triggerControlLoop, static_cast<unsigned long>(1000000 / vehicle::configs::Actuators::LOOP_RATE));
}

void loop()
{
    network.spin(10);

    if (network.isConnected())
    {
        static uint32_t logged_impact_count = 0;
        if (impact_count != logged_impact_count)
        {
            RCUTILS_LOG_WARN_NAMED("ferrari_node", "Impact detected (%.1f g): actuators disarmed", static_cast<double>(last_impact_g));
            logged_impact_count = impact_count;
        }

        publisher_odometry.publish();
        publisher_imu.publish();
        publisher_status.publish();
    }
}

void triggerControlLoop()
{
    NVIC_SET_PENDING(IRQ_SOFTWARE);
}

/**
 * @brief High-priority control loop running on a strict hardware timer.
 * This function interrupts the main loop, ensuring kinematics and safety
 * execute flawlessly even if the micro-ROS serial connection drops or blocks.
 */
void controlLoop()
{
    imu.update();
    encoder.update();

    // Crash Detection: Trigger crash on sudden lateral (Y) or longitudinal (X) spikes
    if (powf(imu.data().accel_x, 2) + powf(imu.data().accel_y, 2) > CRASH_THRESHOLD)
    {
        if (ferrari.isArmed())
        {
            last_impact_g = sqrtf(powf(imu.data().accel_x, 2) + powf(imu.data().accel_y, 2));
            impact_count = impact_count + 1;
        }
        ferrari.executeEmergencyStop();
        ferrari.disarm();
    }

    // Command Timeout
    if (sub_control_cmd.checkTimeout())
    {
        // SerialUSB1.println("Command timeout! Executing emergency stop.");
        ferrari.executeEmergencyStop();
    }

    // Network Disconnect
    if (!network.isConnected())
    {
        // SerialUSB1.println("Network disconnected! Executing emergency stop.");
        ferrari.executeEmergencyStop();
    }

    ferrari.update();
}

// ########################################################################################
// We need to apply these correction given that the feedback from the rotary encoder is
// relative to the left wheel, while the speed command is relative to the center of the
// rear axle.
// ########################################################################################

float correctionFactor(float steering_angle)
{
    using Kinematic = vehicle::configs::Kinematic;
    return 1.0f - ((Kinematic::TRACK_WIDTH * tan(steering_angle)) / (2.0f * Kinematic::WHEELBASE));
}

float feedbackAngularVelocity()
{
    using Kinematic = vehicle::configs::Kinematic;

    float current_steering_angle = actuator_steering.getCurrentSteeringAngle();
    float left_wheel_angular_velocity = encoder.data().angular_speed / Kinematic::BELT_RATIO;

    // vl = v - (v * tan(delta) / L) * (T / 2) -> v = vl / (1 - (T * tan(delta)) / (2 * L))
    return left_wheel_angular_velocity / correctionFactor(current_steering_angle);
}

float feedbackAngularPosition()
{
    using Kinematic = vehicle::configs::Kinematic;

    static float last_left_rad = 0.0f;
    static float center_cumulative_rad = 0.0f;

    float current_steering_angle = actuator_steering.getCurrentSteeringAngle();
    float current_left_rad = encoder.data().cumulative_angle / Kinematic::BELT_RATIO;

    // Apply the steering correction ONLY to the tiny distance moved in this specific tick
    center_cumulative_rad += (current_left_rad - last_left_rad) / correctionFactor(current_steering_angle);
    last_left_rad = current_left_rad;

    return center_cumulative_rad;
}