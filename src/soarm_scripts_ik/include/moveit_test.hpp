#pragma once

#include <cmath>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <variant>
#include <vector>

#include "geometry_msgs/msg/pose.hpp"

namespace ik_tests
{
using geometry_msgs::msg::Pose;

constexpr double DegToRad = M_PI/180.0;

static Pose createArmPose(double x, double y, double z, double qx, double qy, double qz, double qw){}

enum class TargetType {targetPose, targetJoints};
struct ArmTarget{
    TargetType type;
    std::variant<Pose, std::vector<double>> target;
};

    const std::unordered_map<std::string, ArmTarget> StepMap_ = 
    {
    {"HOME" ,       {TargetType::targetJoints, std::vector<double>{0, 27*DEG_TO_RAD, -49*DEG_TO_RAD, 22*DEG_TO_RAD, 92*DEG_TO_RAD}}},
    {"PICK-HOME",   {TargetType::targetJoints, std::vector<double>{-35*DEG_TO_RAD, 63*DEG_TO_RAD, -73*DEG_TO_RAD, 39*DEG_TO_RAD, 102*DEG_TO_RAD}}},
    {"PRE-PICK",    {TargetType::targetJoints, std::vector<double>{-70*DEG_TO_RAD, 63*DEG_TO_RAD, -73*DEG_TO_RAD, 39*DEG_TO_RAD, 102*DEG_TO_RAD}}},
    {"PICK",        {TargetType::targetPose, createArmPose(.209, .235, .060, -.272, -.583, .742, .188)}},
    {"PRE-PLACE",   {TargetType::targetJoints, std::vector<double>{70*DEG_TO_RAD, 63*DEG_TO_RAD, -73*DEG_TO_RAD, 39*DEG_TO_RAD, 102*DEG_TO_RAD}}},
    {"PLACE",       {TargetType::targetPose, createArmPose(.215, -.224, .060, -.688, -.189, .207, .669)}},
    {"PLACE-HOME",  {TargetType::targetJoints, std::vector<double>{35*DEG_TO_RAD, 63*DEG_TO_RAD, -73*DEG_TO_RAD, 39*DEG_TO_RAD, 102*DEG_TO_RAD}}}
    };

    const std::vector<std::string> StepSequence_ =
    {
    "HOME",
    "PRE-PICK",
    "GRIPPER-OPEN",
    "PICK",
    "GRIPPER-APPROACH",
    "GRIPPER-CLOSE",
    "PRE-PICK",
    "GRIPPER-OPEN",
    "PICK",
    "GRIPPER-APPROACH",
    "GRIPPER-CLOSE",
    "PRE-PICK",
    "GRIPPER-OPEN",
    "PICK",
    "GRIPPER-CLOSE",
    "PRE-PICK",
    "HOME"
    };


inline const std::unordered_set<std::string> command_names = {
        "BOX", "EIGHT",
        "GRIPPER-APPROACH", "GRIPPER-BACKOFF",
        "GRIPPER-OPEN", "GRIPPER-CLOSE"
};

using StepMap = std::unordered_map<std::string, ArmTarget>;

inline std::vector<std::string> findUnknownSteps(const std::vector<std::string> & steps, const StepMap & step_map){
    std::vector<std::string> unknown;
    for (const std::string & step : steps){
        if (step_map.find(step) == step_map.end() && command_names.find(step) == command_names.end()){
            unknown.push_back(step);
        }
    }
    return unknown;
}

inline double wrapAngle(const double angle){
    return std::atan2(std::sin(angle), std::cos(angle));
}

inline double fixWristTarget(const double current){
    const double pos = 93 * DegToRad;
    const double neg = -87 * DegToRad;

    if (std::abs(wrapAngle(pos - current)) < std::abs(wrapAngle(neg - current))){
        return pos; 
    } else {
        return neg;
    }
}

inline std::vector<Pose> generateFigEightWaypoints(const Pose & start, const double r, const int steps){
    std::vector<Pose> waypoints;

    const double yc = start.position.y;
    const double zc = start.position.z + r;
    const double zc_low = start.position.z - r;

    for (int i = 0; i <= steps; ++i){
        const double theta = 2.0 * M_PI * i / steps;
        Pose pose = start;
        pose.position.y = yc + r * std::sin(theta);
        pose.position.z = zc - r * std::cos(theta);
        waypoints.push_back(pose);
    }
    for (int i = 0; i <= steps; ++i){
        const double theta = 2.0 * M_PI * i / steps;
        Pose pose = start;
        pose.position.y = yc + r * std::sin(theta);
        pose.position.z = zc_low + r * std::cos(theta);
        waypoints.push_back(pose);
    }
    return waypoints;
}


}