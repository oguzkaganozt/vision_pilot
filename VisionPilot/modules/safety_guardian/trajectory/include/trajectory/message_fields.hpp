#ifndef VISIONPILOT_TRAJECTORY_MESSAGE_FIELDS_HPP
#define VISIONPILOT_TRAJECTORY_MESSAGE_FIELDS_HPP

#include <cmath>
#include <cstdint>

// The arithmetic of filling an autoware_planning_msgs/TrajectoryPoint, kept
// free of ROS so that it is unit tested in a plain CMake build.

namespace trajectory
{
    struct Quaternion
    {
        double x = 0.0, y = 0.0, z = 0.0, w = 1.0;
    };

    // Rotation about z only (planar pose).
    inline Quaternion quaternion_from_yaw(double yaw_rad)
    {
        Quaternion q;
        q.z = std::sin(0.5 * yaw_rad);
        q.w = std::cos(0.5 * yaw_rad);
        return q;
    }

    struct Duration
    {
        std::int32_t sec = 0;
        std::uint32_t nanosec = 0U;
    };

    // builtin_interfaces/Duration for t >= 0 (time_from_start).
    inline Duration duration_from_seconds(double t_s)
    {
        Duration d;
        if (!(t_s > 0.0) || !std::isfinite(t_s))
        {
            return d;
        }
        const double whole = std::floor(t_s);
        std::int64_t ns = std::llround((t_s - whole) * 1e9);
        std::int64_t s = static_cast<std::int64_t>(whole);
        if (ns >= 1000000000LL)
        {
            ns -= 1000000000LL;
            s += 1;
        }
        d.sec = static_cast<std::int32_t>(s);
        d.nanosec = static_cast<std::uint32_t>(ns);
        return d;
    }

    // heading_rate_rps of a point that follows curvature kappa at speed v.
    inline double heading_rate(double v_mps, double curvature) { return v_mps * curvature; }

    // A planar pose: position and heading about z.
    struct Pose2D
    {
        double x = 0.0, y = 0.0, yaw = 0.0;
    };

    // Heading of a quaternion that rotates about z only (yaw of the pose).
    inline double yaw_from_quaternion(double x, double y, double z, double w)
    {
        return std::atan2(2.0 * ((w * z) + (x * y)), 1.0 - (2.0 * ((y * y) + (z * z))));
    }

    // A pose given in the vehicle frame, in the frame the ego pose is given in
    // (map): rotate by the ego heading, then translate by the ego position.
    inline Pose2D to_frame_of(const Pose2D& ego, const Pose2D& local)
    {
        const double c = std::cos(ego.yaw);
        const double s = std::sin(ego.yaw);
        Pose2D out;
        out.x = ego.x + (c * local.x) - (s * local.y);
        out.y = ego.y + (s * local.x) + (c * local.y);
        out.yaw = std::atan2(std::sin(ego.yaw + local.yaw), std::cos(ego.yaw + local.yaw));
        return out;
    }
} // namespace trajectory

#endif // VISIONPILOT_TRAJECTORY_MESSAGE_FIELDS_HPP
