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

        const auto waypoints = generateFigEightWaypoints(start, r, 50);

        ASSERT_EQ(waypoints.size(), static_cast<size_t>((2 * steps) + 2));
        EXPECT_NEAR(waypoints.front().position.z, start.position.z, 1E-9);
        EXPECT_NEAR(waypoints.back().position.z, start.position.z, 1E-9);
        for (const auto & p : waypoints) {
            EXPECT_LE(std::abs(p.position.y - start.position.y), r + 1e-9);
            EXPECT_LE(std::abs(p.position.z - start.position.z), 2 * r + 1e-9);
        }        
    }

    TEST(FigEight, CheckFourWaypoints90Deg){
        Pose start;
        start.position.y = 0.1;
        start.position.z = 0.2;
        const double r = 0.1

        //For mind's eye visualization, for now Circle radius 1 at 1,1
        std::vector<std::vector<double>> calc = {{0,0}, {-1, 1},  {0,2}, {1, 1}}

        const auto waypoints = generateFigEightWaypoints(start, r, 4);

        for (int i = 0; i < waypoints.size(), i++){


        }

        EXPECT_THAT(waypoints, ,1E-9);



    }

    TEST(StepSequence, EveryStepIsKnown)
    {
        const std::vector<std::string> bad = {
            "home", "PRE_PICK", "PRE PICK", "GRIPPER_OPEN", " HOME", "HOME ", 
            "PICK1", "PICKS", "HOEM", "GRIPPER-RELEASE", "APPROACH", ""
        };
        ASSERT_EQ(findUnknownSteps(StepSequence_, StepMap_), std::vector<std::string>{});
        EXPECT_EQ(findUnknownSteps(bad, StepMap_), bad);
        
    }



}
