#include <gtest/gtest.h>

#include <planning/longitudinal_planning.hpp>
#include <trajectory/trajectory_generator.hpp>

#include <cmath>
#include <limits>

namespace
{
    using trajectory::AccelerationModel;
    using trajectory::kHorizonSteps;
    using trajectory::LeadState;
    using trajectory::PathState;
    using trajectory::Trajectory;
    using trajectory::TrajectoryGenerator;

    // Vision Pilot's own longitudinal planner, as the application passes it.
    class IdmModel final : public AccelerationModel
    {
    public:
        explicit IdmModel(double speed_limit) : planner_(planning::LongitudinalPlanner::Config{speed_limit}) {}
        double acceleration(double kappa, double ego_v, bool has_cipo, double cipo_v, double gap) override
        {
            return planner_.compute_acceleration(kappa, ego_v, has_cipo, cipo_v, gap);
        }

    private:
        planning::LongitudinalPlanner planner_;
    };

    class ConstantModel final : public AccelerationModel
    {
    public:
        explicit ConstantModel(double a) : a_(a) {}
        double acceleration(double, double, bool, double, double) override { return a_; }

    private:
        double a_;
    };

    PathState path(double offset, double heading, double kappa)
    {
        PathState p;
        p.valid = true;
        p.offset_m = offset;
        p.heading_rad = heading;
        p.curvature = kappa;
        return p;
    }

    TrajectoryGenerator::Config config()
    {
        TrajectoryGenerator::Config c;
        c.max_speed_mps = 33.3;
        return c;
    }
} // namespace

TEST(TrajectoryGenerator, StraightFreeRoadFollowsPathAndSpeedsUp)
{
    TrajectoryGenerator generator(config());
    IdmModel idm(33.3);
    const Trajectory t = generator.generate(path(0.4, 0.0, 0.0), 10.0, LeadState{}, idm);

    ASSERT_TRUE(t.valid);
    ASSERT_EQ(t.size, kHorizonSteps);
    for (std::size_t k = 0; k < t.size; ++k)
    {
        const auto& p = t.points[k];
        EXPECT_NEAR(p.t_s, 0.1 * static_cast<double>(k), 1e-12);
        EXPECT_NEAR(p.y_m, 0.4, 1e-9);
        EXPECT_NEAR(p.yaw_rad, 0.0, 1e-12);
        EXPECT_LE(p.v_mps, 33.3);
        if (k > 0)
        {
            EXPECT_GT(p.x_m, t.points[k - 1].x_m);
            EXPECT_GE(p.v_mps, t.points[k - 1].v_mps);
        }
    }
    EXPECT_NEAR(t.points[0].v_mps, 10.0, 1e-12);
    EXPECT_GT(t.points[kHorizonSteps - 1].v_mps, 10.0);
}

TEST(TrajectoryGenerator, CurvedPathLiesOnTheArc)
{
    TrajectoryGenerator generator(config());
    ConstantModel cruise(0.0);
    const double kappa = 0.02; // 50 m radius, left
    const Trajectory t = generator.generate(path(0.0, 0.0, kappa), 15.0, LeadState{}, cruise);

    ASSERT_TRUE(t.valid);
    // Centre of the circle is 1/kappa to the left of the start.
    const double cx = 0.0;
    const double cy = 1.0 / kappa;
    for (std::size_t k = 0; k < t.size; ++k)
    {
        const auto& p = t.points[k];
        EXPECT_NEAR(std::hypot(p.x_m - cx, p.y_m - cy), 1.0 / kappa, 1e-6);
        EXPECT_NEAR(p.yaw_rad, kappa * 15.0 * p.t_s, 1e-9);
        EXPECT_DOUBLE_EQ(p.curvature, kappa);
    }
    EXPECT_GT(t.points[kHorizonSteps - 1].y_m, 0.0); // turns left
}

TEST(TrajectoryGenerator, CurvatureIsClampedAndSpeedLimitedOnTightTurns)
{
    TrajectoryGenerator generator(config());
    IdmModel idm(33.3);
    const Trajectory t = generator.generate(path(0.0, 0.0, 1.0), 20.0, LeadState{}, idm);
    ASSERT_TRUE(t.valid);
    EXPECT_DOUBLE_EQ(t.points[0].curvature, 0.2);
    // sqrt(mu*g/kappa) = sqrt(0.2*9.81/0.2) ~= 3.13 m/s: the planner brakes hard.
    EXPECT_LT(t.points[kHorizonSteps - 1].v_mps, t.points[0].v_mps);
    EXPECT_GE(t.points[1].a_mps2, -8.0);
}

TEST(TrajectoryGenerator, ApproachingLeadSlowsDown)
{
    TrajectoryGenerator generator(config());
    IdmModel idm(33.3);
    LeadState lead;
    lead.present = true;
    lead.gap_m = 30.0;
    lead.relative_v_mps = -8.0; // closing at 8 m/s
    const Trajectory t = generator.generate(path(0.0, 0.0, 0.0), 20.0, lead, idm);

    ASSERT_TRUE(t.valid);
    EXPECT_LT(t.points[1].a_mps2, 0.0);
    EXPECT_LT(t.points[kHorizonSteps - 1].v_mps, 20.0);
    // The planned motion never drives through the lead (which keeps 12 m/s).
    const double travelled = t.points[kHorizonSteps - 1].x_m - t.points[0].x_m;
    const double lead_travelled = 12.0 * t.points[kHorizonSteps - 1].t_s;
    EXPECT_LT(travelled, 30.0 + lead_travelled);
}

TEST(TrajectoryGenerator, StoppedVehicleIsNotPlannedBackwards)
{
    TrajectoryGenerator generator(config());
    ConstantModel brake(-3.0);
    const Trajectory t = generator.generate(path(0.0, 0.0, 0.0), 0.5, LeadState{}, brake);
    ASSERT_TRUE(t.valid);
    for (std::size_t k = 0; k < t.size; ++k)
    {
        EXPECT_GE(t.points[k].v_mps, 0.0);
        if (k > 0)
        {
            EXPECT_GE(t.points[k].x_m, t.points[k - 1].x_m);
        }
    }
    EXPECT_DOUBLE_EQ(t.points[kHorizonSteps - 1].v_mps, 0.0);
    EXPECT_DOUBLE_EQ(t.points[kHorizonSteps - 1].a_mps2, 0.0);
}

TEST(TrajectoryGenerator, OriginOffsetMovesTheStartToBaseLink)
{
    TrajectoryGenerator::Config c = config();
    c.origin_to_base_link_x_m = 1.5;
    TrajectoryGenerator generator(c);
    ConstantModel cruise(0.0);
    const Trajectory t = generator.generate(path(0.0, 0.0, 0.0), 5.0, LeadState{}, cruise);
    ASSERT_TRUE(t.valid);
    EXPECT_DOUBLE_EQ(t.points[0].x_m, 1.5);
}

TEST(TrajectoryGenerator, InvalidInputsGiveNoTrajectory)
{
    TrajectoryGenerator generator(config());
    ConstantModel cruise(0.0);
    PathState invalid = path(0.0, 0.0, 0.0);
    invalid.valid = false;
    EXPECT_FALSE(generator.generate(invalid, 5.0, LeadState{}, cruise).valid);

    const double nan = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(generator.generate(path(nan, 0.0, 0.0), 5.0, LeadState{}, cruise).valid);
    EXPECT_FALSE(generator.generate(path(0.0, 0.0, 0.0), nan, LeadState{}, cruise).valid);

    ConstantModel broken(nan);
    EXPECT_FALSE(generator.generate(path(0.0, 0.0, 0.0), 5.0, LeadState{}, broken).valid);
}

TEST(TrajectoryGenerator, RejectsBadConfig)
{
    TrajectoryGenerator::Config c = config();
    c.dt_s = 0.0;
    EXPECT_THROW(TrajectoryGenerator{c}, std::invalid_argument);
    c = config();
    c.min_accel_mps2 = 2.0;
    EXPECT_THROW(TrajectoryGenerator{c}, std::invalid_argument);
}

#include <trajectory/message_fields.hpp>

TEST(MessageFields, QuaternionFromYaw)
{
    const auto q = trajectory::quaternion_from_yaw(M_PI / 2.0);
    EXPECT_NEAR(q.z, std::sqrt(0.5), 1e-12);
    EXPECT_NEAR(q.w, std::sqrt(0.5), 1e-12);
    EXPECT_DOUBLE_EQ(q.x, 0.0);
    EXPECT_DOUBLE_EQ(q.y, 0.0);
}

TEST(MessageFields, DurationFromSeconds)
{
    auto d = trajectory::duration_from_seconds(6.3);
    EXPECT_EQ(d.sec, 6);
    EXPECT_NEAR(static_cast<double>(d.nanosec), 3e8, 1.0);
    d = trajectory::duration_from_seconds(0.9999999999);
    EXPECT_EQ(d.sec, 1);
    EXPECT_EQ(d.nanosec, 0U);
    d = trajectory::duration_from_seconds(-1.0);
    EXPECT_EQ(d.sec, 0);
    EXPECT_EQ(d.nanosec, 0U);
}

TEST(MessageFields, HeadingRate)
{
    EXPECT_DOUBLE_EQ(trajectory::heading_rate(10.0, 0.02), 0.2);
}

TEST(MessageFields, VehicleFrameToMap)
{
    const trajectory::Pose2D ego{10.0, 5.0, M_PI / 2.0};
    const trajectory::Pose2D ahead = trajectory::to_frame_of(ego, {2.0, 0.0, 0.0});
    EXPECT_NEAR(ahead.x, 10.0, 1e-12);
    EXPECT_NEAR(ahead.y, 7.0, 1e-12);
    EXPECT_NEAR(ahead.yaw, M_PI / 2.0, 1e-12);
    const trajectory::Pose2D left = trajectory::to_frame_of(ego, {0.0, 1.0, 0.1});
    EXPECT_NEAR(left.x, 9.0, 1e-12);
    EXPECT_NEAR(left.y, 5.0, 1e-12);
    // Heading wraps to (-pi, pi].
    const trajectory::Pose2D wrapped = trajectory::to_frame_of({0.0, 0.0, 3.0}, {0.0, 0.0, 0.5});
    EXPECT_NEAR(wrapped.yaw, 3.5 - 2.0 * M_PI, 1e-12);
}

TEST(MessageFields, YawFromQuaternion)
{
    const auto q = trajectory::quaternion_from_yaw(-2.5);
    EXPECT_NEAR(trajectory::yaw_from_quaternion(q.x, q.y, q.z, q.w), -2.5, 1e-12);
}
