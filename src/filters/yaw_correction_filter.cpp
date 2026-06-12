#include "yaw_correction_filter.hpp"

namespace filters {

void YawCorrectionFilter::CaptureReference(pose_converter::TrackerIndex trackerIndex,
                                           const pose_converter::Quaternion &orientation,
                                           double referenceYaw) {
    if (trackerIndex >= m_corrections.size()) {
        m_corrections.resize(trackerIndex + 1);
    }
    // Offset the tracker's current heading onto the reference heading.
    const double trackerYaw = pose_converter::YawAngleAboutUp(orientation);

    std::lock_guard<std::mutex> lock(m_mutex);
    m_corrections[trackerIndex] = pose_converter::YawAboutUp(referenceYaw - trackerYaw);
}

void YawCorrectionFilter::Apply(pose_converter::Skeleton &skeleton) {
    std::lock_guard<std::mutex> lock(m_mutex);

    for (pose_converter::Bone &bone : skeleton) {
        if (bone.trackerIndex >= m_corrections.size()) {
            continue; // no reset captured for this tracker yet
        }

        // World-frame yaw, so it left-multiplies the orientation.
        bone.joint.tilt = pose_converter::Multiply(m_corrections[bone.trackerIndex], bone.joint.tilt);
    }
}

} // namespace filters
