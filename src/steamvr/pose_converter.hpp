#pragma once

#include <openvr_driver.h>

#include <array>
#include <cstddef>
#include <string_view>
#include <vector>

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
    Quaternion tilt;
    Vector3 angularVelocity;  // for future use
};

// A marking for a root bone
inline constexpr std::size_t kNoParent = static_cast<std::size_t>(-1);

struct Bone {
    std::string_view trackerName;
    double length = 0.0;
    std::size_t parentIndex = kNoParent;
    SkeletonJoint joint;
};

// Tree of bones
using Skeleton = std::vector<Bone>;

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

struct TrackerPose {
    std::string_view trackerName;
    vr::DriverPose_t pose;
};

using TrackerPoseList = std::vector<TrackerPose>;

// Resolves a tracker pose for every bone using tilts
TrackerPoseList ConvertSkeletonToTrackerPoses(const Skeleton &skeleton, const Vector3 &headPosition);

} // namespace pose_converter
