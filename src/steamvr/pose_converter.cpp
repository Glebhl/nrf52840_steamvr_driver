#include "pose_converter.hpp"

#include <cstddef>

namespace pose_converter {
namespace {

vr::HmdQuaternion_t ToOpenVrQuaternion(const Quaternion &rotation) {
    vr::HmdQuaternion_t q = {};
    q.w = rotation.w;
    q.x = rotation.x;
    q.y = rotation.y;
    q.z = rotation.z;
    return q;
}

vr::HmdQuaternion_t IdentityQuaternion() {
    vr::HmdQuaternion_t q = {};
    q.w = 1.0;
    return q;
}

vr::DriverPose_t ToDriverPose(const SkeletonJoint &joint) {
    vr::DriverPose_t pose = {};

    pose.qWorldFromDriverRotation = IdentityQuaternion();
    pose.qDriverFromHeadRotation = IdentityQuaternion();
    pose.vecPosition[0] = joint.position.x;
    pose.vecPosition[1] = joint.position.y;
    pose.vecPosition[2] = joint.position.z;
    pose.qRotation = ToOpenVrQuaternion(joint.rotation);
    pose.result = joint.isTracked
                      ? vr::TrackingResult_Running_OK
                      : vr::TrackingResult_Uninitialized;
    pose.poseIsValid = joint.isTracked;
    pose.deviceIsConnected = joint.isTracked;

    return pose;
}

TrackerPose MakeTrackerPose(std::string_view trackerName, const SkeletonJoint &joint) {
    TrackerPose trackerPose = {};
    trackerPose.trackerName = trackerName;
    trackerPose.pose = ToDriverPose(joint);
    trackerPose.isTracked = joint.isTracked;
    return trackerPose;
}

} // namespace

TrackerPoseList ConvertSkeletonToTrackerPoses(const SkeletonPose &skeleton) {
    TrackerPoseList trackerPoses = {};

    for (std::size_t index = 0; index < kTrackerDefinitions.size(); ++index) {
        trackerPoses[index] = MakeTrackerPose(kTrackerDefinitions[index].name, skeleton[index]);
    }

    return trackerPoses;
}

} // namespace pose_converter
