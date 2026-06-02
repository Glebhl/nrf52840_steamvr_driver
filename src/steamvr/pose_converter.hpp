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

// A single joint of the skeleton. Only the orientation (tilt) and angular
// velocity are stored; tracker positions are derived from the tilts, bone
// lengths and head position via forward kinematics. The angular velocity is
// currently unused and kept for future use.
struct SkeletonJoint {
    Quaternion tilt;
    Vector3 angularVelocity;
};

// Marks a bone whose start point is the head position rather than another
// bone's endpoint (i.e. a root of the skeleton tree).
inline constexpr std::size_t kNoParent = static_cast<std::size_t>(-1);

// A bone grows from its parent's endpoint (or the head, for a root bone). It
// carries the tracker it drives, the bone length, the index of its parent bone
// and the joint orientation. The order of bones in the skeleton is irrelevant:
// a child may appear before its parent, the parent is always resolved first.
struct Bone {
    std::string_view trackerName;
    double length = 0.0;
    std::size_t parentIndex = kNoParent;
    SkeletonJoint joint;
};

// The skeleton is a dynamic tree of bones; the count and branching are
// arbitrary. A bone's parentIndex references another bone, forming the
// hierarchy (e.g. spine bones chain, while both legs branch off the pelvis).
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

// Computes a tracker pose for every bone in the skeleton. Each bone's position
// is accumulated along the chain starting from the head position: the bone
// vector (its length) is rotated by the joint tilt and added to the running
// position.
TrackerPoseList ConvertSkeletonToTrackerPoses(const Skeleton &skeleton, const Vector3 &headPosition);

} // namespace pose_converter
