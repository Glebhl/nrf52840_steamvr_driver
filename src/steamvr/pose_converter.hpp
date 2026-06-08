#pragma once

#include <openvr_driver.h>

#include <array>
#include <cstddef>
#include <cstdint>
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

// Maps a transmitter's hardware id (RadioPacket::devId) to the skeleton tracker
// it drives. For now assignments are fixed at compile time; replace each
// placeholder devId with the id printed by the corresponding physical board.
// A `trackerName` must match one of kTrackerDefinitions above.
struct TrackerAssignment {
    uint32_t devId;
    std::string_view trackerName;
};

inline constexpr std::array<TrackerAssignment, 6> kTrackerAssignments = {{
    {0x00000001, "waist"},
    {0xEBAE8F5C, "chest"},
    {0x00000003, "left_knee"},
    {0x00000004, "right_knee"},
    {0x00000005, "left_foot"},
    {0x00000006, "right_foot"},
}};

struct TrackerPose {
    std::string_view trackerName;
    vr::DriverPose_t pose;
};

using TrackerPoseList = std::vector<TrackerPose>;

// Converts a tracker's fused orientation from the transmitter's body frame
// (X forward, Y right, Z down — aerospace/NED style) into SteamVR's frame
// (X right, Y up, Z back). Without this the rotation axes come out permuted
// and inverted (yaw looks like roll, pitch flipped, etc.).
Quaternion SensorOrientationToSteamVr(const Quaternion &sensor);

// Resolves a tracker pose for every bone using tilts
TrackerPoseList ConvertSkeletonToTrackerPoses(const Skeleton &skeleton, const Vector3 &headPosition);

} // namespace pose_converter
