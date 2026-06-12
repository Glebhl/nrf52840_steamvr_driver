#pragma once

#include <openvr_driver.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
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
    Vector3 linearAcceleration;
    Vector3 angularVelocity;
};

using TrackerIndex = std::size_t;
using TrackerName = std::string;

// A marking for a root bone
inline constexpr std::size_t kNoParent = static_cast<std::size_t>(-1);
inline constexpr TrackerIndex kInvalidTrackerIndex = static_cast<TrackerIndex>(-1);

struct Bone {
    TrackerName trackerName = "N/A";
    TrackerIndex trackerIndex = kInvalidTrackerIndex;
    double length = 0.0;
    Vector3 parentOffset;
    std::size_t parentIndex = kNoParent;
    SkeletonJoint joint;
};

// Tree of bones
using Skeleton = std::vector<Bone>;

std::optional<TrackerIndex> FindTrackerIndexByName(Skeleton &skeleton, std::string_view name);

// Maps a transmitter's hardware id (RadioPacket::devId) to the skeleton tracker
// it drives. For now assignments are fixed at compile time; replace each
// placeholder devId with the id printed by the corresponding physical board.
struct TrackerAssignment {
    uint32_t devId;
    TrackerIndex trackerIndex;
};

inline std::array<TrackerAssignment, 6> kTrackerAssignments = {{
    {0xEBAE8F5C, 0}, // TODO replace the number with real index 
}};

// Hamilton quaternion product a * b (composition of rotations).
Quaternion Multiply(const Quaternion &a, const Quaternion &b);

// Quaternion conjugate, i.e. the inverse rotation for a unit quaternion.
Quaternion Conjugate(const Quaternion &q);

// Builds a quaternion from Euler angles in degrees about the bone-local axes
// (pitch about +X, yaw about +Y, roll about +Z), applied yaw -> pitch -> roll.
Quaternion QuaternionFromEuler(double pitchDeg, double yawDeg, double rollDeg);

// Heading (rotation about the world up axis, +Y) of an orientation, in radians.
// Computed from the projection of the forward axis onto the horizontal plane,
// so it is robust to pitch / roll. Used to align tracker yaw to the HMD.
double YawAngleAboutUp(const Quaternion &orientation);

// Pure-yaw rotation about the world up axis (+Y) by the given angle in radians.
Quaternion YawAboutUp(double yawRad);

struct TrackerPose {
    TrackerIndex trackerIndex = kInvalidTrackerIndex;
    vr::DriverPose_t pose;
};

using TrackerPoseList = std::vector<TrackerPose>;

enum class ResolveState : char {
    Unresolved,
    Resolving,
    Resolved,
};

struct ConversionWorkspace {
    std::vector<Vector3> endpoints;
    std::vector<ResolveState> states;
};

// Converts a tracker's fused orientation from the transmitter's body frame
// (X forward, Y right, Z down — aerospace/NED style) into SteamVR's frame
// (X right, Y up, Z back). Without this the rotation axes come out permuted
// and inverted (yaw looks like roll, pitch flipped, etc.).
Quaternion SensorOrientationToSteamVr(const Quaternion &sensor);

// Resolves a tracker pose for every bone using tilts
void ConvertSkeletonToTrackerPoses(const Skeleton &skeleton, const Vector3 &headPosition,
                                   ConversionWorkspace &workspace, TrackerPoseList &trackerPoses);

} // namespace pose_converter
