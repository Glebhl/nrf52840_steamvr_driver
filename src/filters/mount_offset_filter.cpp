#include "mount_offset_filter.hpp"

#include "../config/json_config.hpp"
#include <array>
#include <optional>

namespace filters {
namespace {

std::array<pose_converter::Quaternion, pose_converter::kTrackerCount> BuildTrackerMounts() {
    std::array<pose_converter::Quaternion, pose_converter::kTrackerCount> trackerMounts = {};

    for (const config::TrackerConfig &tracker : config::get().trackers) {
        const std::optional<pose_converter::TrackerIndex> trackerIndex =
            pose_converter::FindTrackerIndexByName(tracker.name);
        if (!trackerIndex) {
            continue;
        }

        const config::MountOffsetDeg &mount = tracker.mountOffsetDeg;
        trackerMounts[*trackerIndex] = pose_converter::QuaternionFromEuler(mount.pitch, mount.yaw, mount.roll);
    }

    return trackerMounts;
}

} // namespace

pose_converter::Quaternion MountOffsetFilter::MountRotationFor(pose_converter::TrackerIndex trackerIndex) {
    // Config names are normalized once into indices so Apply() can stay on the
    // frame path without string hashing or comparison.
    static const std::array<pose_converter::Quaternion, pose_converter::kTrackerCount> trackerMounts =
        BuildTrackerMounts();

    if (trackerIndex >= trackerMounts.size()) {
        return {};
    }

    return trackerMounts[trackerIndex];
}

void MountOffsetFilter::Apply(pose_converter::Skeleton &skeleton) {
    for (pose_converter::Bone &bone : skeleton) {
        // The mount is the tracker orientation relative to the bone tilt, so it
        // is removed by right-multiplying its conjugate.
        const pose_converter::Quaternion mount = MountRotationFor(bone.trackerIndex);
        bone.joint.tilt = pose_converter::Multiply(bone.joint.tilt, pose_converter::Conjugate(mount));
    }
}

} // namespace filters
