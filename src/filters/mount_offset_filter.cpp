#include "mount_offset_filter.hpp"

#include <array>

namespace filters {
namespace {

using pose_converter::Quaternion;

// Fixed mounting rotation for a tracker, authored in human-friendly Euler
// angles in degrees. Rotations are applied yaw, then pitch, then roll about the
// bone-local axes (see pose_converter::QuaternionFromEuler). A `trackerName`
// must match one of pose_converter::kTrackerDefinitions.
struct TrackerMount {
    std::string_view trackerName;
    double pitchDeg;  // about +X (right): tilt forward / back
    double yawDeg;    // about +Y (up): turn left / right
    double rollDeg;   // about +Z (back): lean sideways
};

// Fixed mounting poses for now — measure these on the real rig and replace the
// placeholders below.
constexpr std::array<TrackerMount, 6> kTrackerMounts = {{
    {"chest",      90.0, 180.0, 180.0},
    {"waist",      90.0, 180.0, 180.0},
    {"left_knee",  90.0, 180.0, 180.0},
    {"right_knee", 90.0, 180.0, 180.0},
    {"left_foot",  90.0, 180.0, 180.0},
    {"right_foot", 90.0, 180.0, 180.0},
}};

} // namespace

pose_converter::Quaternion MountOffsetFilter::MountRotationFor(std::string_view trackerName) {
    for (const TrackerMount &mount : kTrackerMounts) {
        if (mount.trackerName == trackerName) {
            return pose_converter::QuaternionFromEuler(mount.pitchDeg, mount.yawDeg, mount.rollDeg);
        }
    }

    return {}; // unknown tracker: identity, no shift
}

void MountOffsetFilter::Apply(pose_converter::Skeleton &skeleton) {
    for (pose_converter::Bone &bone : skeleton) {
        // The mount is the tracker orientation relative to the bone tilt, so it
        // is removed by right-multiplying its conjugate.
        const Quaternion mount = MountRotationFor(bone.trackerName);
        bone.joint.tilt = pose_converter::Multiply(bone.joint.tilt, pose_converter::Conjugate(mount));
    }
}

} // namespace filters
