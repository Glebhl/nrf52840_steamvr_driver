#pragma once

#include <openvr_driver.h>

#include <array>
#include <string_view>

namespace pose_converter {

struct Vector3 {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

struct Quaternion {
    double w = 1.0;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

struct SkeletonJoint {
    Vector3 position;
    Quaternion rotation;
    bool isTracked = true;
};

struct TrackerDefinition {
    const char *name;
    const char *serialNumber;
};

inline constexpr std::array<TrackerDefinition, 6> kTrackerDefinitions = {{
    {"waist", "MYTRACKER_WAIST"},
    {"chest", "MYTRACKER_CHEST"},
    {"left_knee", "MYTRACKER_LEFT_KNEE"},
    {"right_knee", "MYTRACKER_RIGHT_KNEE"},
    {"left_foot", "MYTRACKER_LEFT_FOOT"},
    {"right_foot", "MYTRACKER_RIGHT_FOOT"},
}};

using SkeletonPose = std::array<SkeletonJoint, kTrackerDefinitions.size()>;

struct TrackerPose {
    std::string_view trackerName;
    vr::DriverPose_t pose;
    bool isTracked = true;
};

using TrackerPoseList = std::array<TrackerPose, kTrackerDefinitions.size()>;

TrackerPoseList ConvertSkeletonToTrackerPoses(const SkeletonPose &skeleton);

} // namespace pose_converter
