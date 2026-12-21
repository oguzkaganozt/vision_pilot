#include <trajectory/trajectory_generator.hpp>

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace trajectory
{
    namespace
    {
        constexpr double kStraight = 1e-6; // |kappa| below this is a straight line

        // Pose on a constant-curvature arc, s metres from (x0, y0, yaw0).
        void arc_pose(double x0, double y0, double yaw0, double kappa, double s,
                      double& x, double& y, double& yaw)
        {
            yaw = yaw0 + (kappa * s);
            if (std::abs(kappa) < kStraight)
            {
                x = x0 + (s * std::cos(yaw0));
                y = y0 + (s * std::sin(yaw0));
            }
            else
            {
                x = x0 + ((std::sin(yaw) - std::sin(yaw0)) / kappa);
                y = y0 - ((std::cos(yaw) - std::cos(yaw0)) / kappa);
            }
        }

        bool finite(double value) { return std::isfinite(value); }
    } // namespace

    TrajectoryGenerator::TrajectoryGenerator(const Config& config)
        : config_(config)
    {
        if (!((config_.dt_s > 0.0) && finite(config_.dt_s)))
        {
            throw std::invalid_argument("TrajectoryGenerator: dt_s must be finite and > 0");
        }
        if (!((config_.max_speed_mps > 0.0) && finite(config_.max_speed_mps)))
        {
            throw std::invalid_argument("TrajectoryGenerator: max_speed_mps must be finite and > 0");
        }
        if (!((config_.max_curvature > 0.0) && finite(config_.max_curvature)))
        {
            throw std::invalid_argument("TrajectoryGenerator: max_curvature must be finite and > 0");
        }
        if (!(config_.min_accel_mps2 < config_.max_accel_mps2))
        {
            throw std::invalid_argument("TrajectoryGenerator: min_accel_mps2 must be below max_accel_mps2");
        }
    }

    Trajectory TrajectoryGenerator::generate(const PathState& path, const double ego_v_mps,
                                             const LeadState& lead, AccelerationModel& model) const
    {
        Trajectory out;
        if (!path.valid || !finite(path.offset_m) || !finite(path.heading_rad) ||
            !finite(path.curvature) || !finite(ego_v_mps))
        {
            return out; // invalid: the adapter then stops publishing and control stops the vehicle
        }

        const double kappa = std::clamp(path.curvature, -config_.max_curvature, config_.max_curvature);
        const double x0 = config_.origin_to_base_link_x_m;
        const double y0 = path.offset_m;
        const double yaw0 = path.heading_rad;
        const double dt = config_.dt_s;

        double v = std::clamp(ego_v_mps, 0.0, config_.max_speed_mps);
        double s = 0.0;
        double gap = lead.gap_m;
        // The lead is assumed to keep its speed over the horizon.
        const double lead_v = std::max(0.0, v + lead.relative_v_mps);

        for (std::size_t k = 0U; k < kHorizonSteps; ++k)
        {
            const double relative_v = lead_v - v;
            // IDM's delta_v is the closing speed, ego minus lead (positive when
            // approaching). LeadState carries lead minus ego, as the CIPO
            // fusion reports it, so it is negated here. On a free road the
            // planner ignores it; it gets the speed limit, as Vision Pilot's
            // control loop passes.
            const double cipo_v = lead.present ? -relative_v : config_.max_speed_mps;
            double a = model.acceleration(kappa, v, lead.present, cipo_v, gap);
            if (!finite(a))
            {
                return Trajectory{}; // never hand the follower a NaN
            }
            a = std::clamp(a, config_.min_accel_mps2, config_.max_accel_mps2);
            if ((v <= 0.0) && (a < 0.0))
            {
                a = 0.0; // stopped: hold, do not plan reversing
            }

            TrajectoryPoint& p = out.points[k];
            p.t_s = static_cast<double>(k) * dt;
            arc_pose(x0, y0, yaw0, kappa, s, p.x_m, p.y_m, p.yaw_rad);
            p.v_mps = v;
            p.a_mps2 = a;
            p.curvature = kappa;

            // Advance one step: speed stays in [0, max_speed].
            const double v_next = std::clamp(v + (a * dt), 0.0, config_.max_speed_mps);
            s += 0.5 * (v + v_next) * dt;
            if (lead.present)
            {
                gap += relative_v * dt;
            }
            v = v_next;
        }

        out.size = kHorizonSteps;
        out.valid = true;
        return out;
    }
} // namespace trajectory
