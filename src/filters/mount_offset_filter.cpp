#include "mount_offset_filter.hpp"

#include "../config/json_config.hpp"
#include <string>
#include <unordered_map>

namespace filters {
namespace {

std::unordered_map<std::string, pose_converter::Quaternion> trackerMounts; 

void loadTrackerMounts() {
    for (const config::TrackerConfig &tracker : config::get().trackers) {
        const config::MountOffsetDeg &mount = tracker.mountOffsetDeg;
        trackerMounts[tracker.name] = pose_converter::QuaternionFromEuler(mount.pitch, mount.yaw, mount.roll);
    }
}

} // namespace

pose_converter::Quaternion MountOffsetFilter::MountRotationFor(std::string_view trackerName) {
    const auto mount = trackerMounts.find(std::string(trackerName));
    if (mount != trackerMounts.end()) {
        return mount->second;
    }

    return {}; // unknown tracker: identity, no shift
}

void MountOffsetFilter::Apply(pose_converter::Skeleton &skeleton) {
    for (pose_converter::Bone &bone : skeleton) {
        // The mount is the tracker orientation relative to the bone tilt, so it
        // is removed by right-multiplying its conjugate.
        const pose_converter::Quaternion mount = MountRotationFor(bone.trackerName);
        bone.joint.tilt = pose_converter::Multiply(bone.joint.tilt, pose_converter::Conjugate(mount));
    }
}

} // namespace filters
