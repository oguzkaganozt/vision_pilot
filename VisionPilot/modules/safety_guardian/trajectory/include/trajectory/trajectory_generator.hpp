#ifndef VISIONPILOT_TRAJECTORY_GENERATOR_HPP
#define VISIONPILOT_TRAJECTORY_GENERATOR_HPP

#include <array>
#include <cstddef>

// ─── Trajectory output ────────────────────────────────────────────────────────
//
//  Vision Pilot's trajectory mode: in place of a steering angle and an
//  acceleration for the vehicle, it publishes the trajectory it wants driven,
//  so that a downstream trajectory follower (Autoware's control) drives it.
//
//  Lateral : the ego path that AutoSteer predicts, as LateralFusion tracks it
//            (offset, heading and curvature of the path at the ego).
//  Speed   : the rule-based longitudinal planner (IDM with a curvature speed
//            limit), rolled forward over the horizon along that path, with the
//            CIPO assumed to keep its speed.
//
//  Frame   : the vehicle frame at the time of the camera frame, origin at
//            base_link (rear axle centre), x forward, y left, z up.
//  Grid    : kHorizonSteps points, dt apart, from t = 0. The default 64 x 0.1 s
//            (6.4 s) matches AutoE2E's output grid, so both feed the same
//            trajectory adapter.
//
//  No allocation after construction: fixed-size arrays only.
// ─────────────────────────────────────────────────────────────────────────────

namespace trajectory
{
    inline constexpr std::size_t kHorizonSteps = 64;

    struct TrajectoryPoint
    {
        double t_s = 0.0;        // time from the camera frame [s]
        double x_m = 0.0;        // base_link frame [m]
        double y_m = 0.0;        // base_link frame [m], +left
        double yaw_rad = 0.0;    // heading in base_link frame [rad], +left
        double v_mps = 0.0;      // longitudinal speed [m/s], >= 0
        double a_mps2 = 0.0;     // longitudinal acceleration [m/s²]
        double curvature = 0.0;  // path curvature [1/m], +left
    };

    struct Trajectory
    {
        bool valid = false;
        std::size_t size = 0U;   // number of points in use (kHorizonSteps when valid)
        std::array<TrajectoryPoint, kHorizonSteps> points{};
    };

    // The ego path at the ego, as LateralFusion reports it (x forward, y left).
    struct PathState
    {
        bool valid = false;
        double offset_m = 0.0;    // lateral position of the path at the ego, +left
                                  // (LateralFusionEstimate::cte_m: +ve = ego right of path)
        double heading_rad = 0.0; // path heading relative to the ego, +left (yaw_rad)
        double curvature = 0.0;   // path curvature [1/m], +left (curvature)
    };

    // What the longitudinal planner needs about the closest in-path object.
    struct LeadState
    {
        bool present = false;
        double gap_m = 9999.0;          // bumper-to-bumper gap [m]
        double relative_v_mps = 0.0;    // lead speed minus ego speed [m/s]; negative = approaching
    };

    // The acceleration law, so this module needs no MPC or solver: Vision Pilot
    // passes its LongitudinalPlanner, the tests pass their own.
    class AccelerationModel
    {
    public:
        virtual ~AccelerationModel() = default;
        // Same arguments as planning::LongitudinalPlanner::compute_acceleration.
        // cipo_v is IDM's delta_v: the closing speed, ego minus lead, positive
        // when approaching (the generator converts LeadState::relative_v_mps).
        virtual double acceleration(double kappa, double ego_v, bool has_cipo,
                                    double cipo_v, double cipo_distance) = 0;
    };

    class TrajectoryGenerator
    {
    public:
        struct Config
        {
            double dt_s = 0.1;                     // grid step [s]
            double origin_to_base_link_x_m = 0.0;  // fusion origin (camera ground point)
                                                   // ahead of base_link [m]
            double max_curvature = 0.2;            // clamp [1/m] (~5 m radius)
            double max_speed_mps = 33.3;           // never plan above this [m/s]
            double min_accel_mps2 = -8.0;          // clamp, as the CARLA bridge does
            double max_accel_mps2 = 1.5;
        };

        explicit TrajectoryGenerator(const Config& config);

        // One trajectory for the current frame. Invalid when the path is.
        Trajectory generate(const PathState& path, double ego_v_mps, const LeadState& lead,
                            AccelerationModel& model) const;

    private:
        Config config_;
    };
} // namespace trajectory

#endif // VISIONPILOT_TRAJECTORY_GENERATOR_HPP
