#include <gtest/gtest.h>
#include "include/moveit_test.hpp"

//Come up with more tests
using namespace ik_tests;
{
    TEST(WristFix, PickNearestHorizAngle){
        EXPECT_NEAR(fixWristTarget(90 * DegToRad), 93 * DegToRad,1E-9);
        EXPECT_NEAR(fixWristTarget(-90 * DegToRad), -87 * DegToRad, 1E-9);

        //Check Near vertical angles, for now if at exactly at vertical shouldn't matter which target
        EXPECT_NEAR(fixWristTarget(179 * DegToRad), 93 * DegToRad,1E-9);
        EXPECT_NEAR(fixWristTarget(181 * DegToRad), -87 * DegToRad,1E-9);
        EXPECT_NEAR(fixWristTarget(-1), -87 * DegToRad, 1E-9);
        EXPECT_NEAR(fixWristTarget(1), 93 * DegToRad, 1E-9);

    }

    TEST(WristFix, CheckAngleWraparound){
        EXPECT_NEAR(wrapAngle(270 * DegToRad), -87 * DegToRad, 1E-9);
        EXPECT_NEAR(wrapAngle(450 * DegToRad), 93 * DegToRad, 1E-9);
        EXPECT_NEAR(wrapAngle(-270 * DegToRad), 93 * DegToRad, 1E-9);
        EXPECT_NEAR(wrapAngle(-450 * DegToRad), -87 * DegToRad, 1E-9);

    }

    TEST(FigEight, ClosesAndStaysInbound){
        Pose start;
        start.position.y = 0.1;
        start.position.z = 0.2;
        const double r = 0.05;
        int steps = 50;

        const auto waypoints = generateFigEightWaypoints(start, r, steps);

        ASSERT_EQ(waypoints.size(), (2 * steps) + 2);
        EXPECT_NEAR(waypoints.front().position.z, start.position.z, 1E-9);
        EXPECT_NEAR(waypoints.back().position.z, start.position.z, 1E-9);
        for (const auto & p : wp) {
            EXPECT_LE(std::abs(p.position.y - start.position.y), r + 1e-9);
            EXPECT_LE(std::abs(p.position.z - start.position.z), 2 * r + 1e-9);
        }        

    }

    TEST(StepSequence, EveryStepIsKnown)
    {
        
        EXPECT_EQ(findUnknownSteps(kStepSequence, kStepMap), std::vector<std::string>{});
    }



}
