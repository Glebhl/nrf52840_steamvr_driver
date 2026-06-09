#include "yaw_correction_filter.hpp"

namespace filters {

void YawCorrectionFilter::CaptureReference(std::string_view trackerName,
                                           const pose_converter::Quaternion &orientation,
                                           double referenceYaw) {
    // Offset the tracker's current heading onto the reference heading.
    const double trackerYaw = pose_converter::YawAngleAboutUp(orientation);

    std::lock_guard<std::mutex> lock(m_mutex);
    m_corrections[trackerName] = pose_converter::YawAboutUp(referenceYaw - trackerYaw);
}

void YawCorrectionFilter::Apply(pose_converter::Skeleton &skeleton) {
    std::lock_guard<std::mutex> lock(m_mutex);

    for (pose_converter::Bone &bone : skeleton) {
        const auto it = m_corrections.find(bone.trackerName);
        if (it == m_corrections.end()) {
            continue; // no reset captured for this tracker yet
        }

        // World-frame yaw, so it left-multiplies the orientation.
        bone.joint.tilt = pose_converter::Multiply(it->second, bone.joint.tilt);
    }
}

} // namespace filters
