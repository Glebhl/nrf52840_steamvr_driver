#include "full_reset_filter.hpp"

namespace filters {

void FullResetFilter::CaptureReference(pose_converter::TrackerIndex trackerIndex,
                                       const pose_converter::Quaternion &orientation,
                                       const pose_converter::Quaternion &referenceOrientation) {
    std::lock_guard<std::mutex> lock(m_mutex);

    if (trackerIndex >= m_corrections.size()) {
        m_corrections.resize(trackerIndex + 1);
    }

    m_corrections[trackerIndex] =
        pose_converter::Multiply(referenceOrientation, pose_converter::Conjugate(orientation));
}

void FullResetFilter::Apply(pose_converter::Skeleton &skeleton) {
    std::lock_guard<std::mutex> lock(m_mutex);

    for (pose_converter::Bone &bone : skeleton) {
        if (bone.trackerIndex >= m_corrections.size()) {
            continue;
        }

        bone.joint.tilt = pose_converter::Multiply(m_corrections[bone.trackerIndex], bone.joint.tilt);
    }
}

} // namespace filters
