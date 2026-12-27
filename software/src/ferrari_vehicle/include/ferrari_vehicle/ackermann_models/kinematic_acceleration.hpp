#pragma once

#include "ferrari_vehicle/vehicle_model.hpp"

#include <algorithm>
#include <cmath>

namespace vehicle_models::ackermann::kinematic_acceleration
{

    struct Params
    {
        double wheelbase{0.218};
        double max_accel{1.5};
        double max_steer{0.3448};
    };

    class Model : public VehicleModel<Model, 4, 2>
    {
    public:
        using Base = VehicleModel<Model, 4, 2>;
        using StateVector = Base::StateVector;
        using ControlVector = Base::ControlVector;
        using StateJacobian = Base::StateJacobian;
        using ControlJacobian = Base::ControlJacobian;

        explicit Model(const Params &params) : params_(params) {}

        const Params &params() const { return params_; }

        StateVector stepImpl(const StateVector &state, const ControlVector &control, double dt) const
        {
            const ControlVector u = sanitizeControlImpl(control);
            auto f = [this](const StateVector &x, const ControlVector &u_in)
            {
                return continuousDynamics(x, u_in);
            };
            return rk4Step<StateVector, ControlVector>(f, state, u, dt);
        }

        void getLinearizedImpl(const StateVector &state, const ControlVector &control, double dt, StateJacobian &A, ControlJacobian &B) const
        {
            const ControlVector u = sanitizeControlImpl(control);
            const double yaw = state(2);
            const double v = state(3);
            const double tan_delta = std::tan(u(1));
            const double cos_delta = std::cos(u(1));

            StateJacobian Ac = StateJacobian::Zero();
            Ac(0, 2) = -v * std::sin(yaw);
            Ac(0, 3) = std::cos(yaw);
            Ac(1, 2) = v * std::cos(yaw);
            Ac(1, 3) = std::sin(yaw);
            Ac(2, 3) = tan_delta / params_.wheelbase;

            ControlJacobian Bc = ControlJacobian::Zero();
            Bc(2, 1) = v / (params_.wheelbase * cos_delta * cos_delta);
            Bc(3, 0) = 1.0;

            A = StateJacobian::Identity() + Ac * dt;
            B = Bc * dt;
        }

        ControlVector sanitizeControlImpl(const ControlVector &control) const
        {
            ControlVector u = control;
            u(0) = std::clamp(u(0), -params_.max_accel, params_.max_accel);
            u(1) = std::clamp(u(1), -params_.max_steer, params_.max_steer);
            return u;
        }

    private:
        StateVector continuousDynamics(const StateVector &x, const ControlVector &u) const
        {
            StateVector xdot;
            xdot(0) = x(3) * std::cos(x(2));
            xdot(1) = x(3) * std::sin(x(2));
            xdot(2) = x(3) * std::tan(u(1)) / params_.wheelbase;
            xdot(3) = u(0);
            return xdot;
        }

        Params params_;
    };

}
