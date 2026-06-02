#include "pose_converter.hpp"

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

Vector3 Rotate(const Quaternion &q, const Vector3 &v) {
    const double tx = 2.0 * (q.y * v.z - q.z * v.y);
    const double ty = 2.0 * (q.z * v.x - q.x * v.z);
    const double tz = 2.0 * (q.x * v.y - q.y * v.x);

    return {
        v.x + q.w * tx + (q.y * tz - q.z * ty),
        v.y + q.w * ty + (q.z * tx - q.x * tz),
        v.z + q.w * tz + (q.x * ty - q.y * tx),
    };
}

enum class ResolveState : char {
    Unresolved,
    Resolving,
    Resolved,
};


const Vector3 &ResolveEndpoint(std::size_t index, const Skeleton &skeleton, const Vector3 &headPosition,
                               std::vector<Vector3> &endpoints, std::vector<ResolveState> &states) {
    if (states[index] == ResolveState::Resolved) {
        return endpoints[index];
    }

    const Bone &bone = skeleton[index];
    states[index] = ResolveState::Resolving;

    // A bone starts at its parent's endpoint, or at the head when it has no
    // parent (or the parent link is invalid / would form a cycle).
    Vector3 start = headPosition;
    const std::size_t parent = bone.parentIndex;
    if (parent < skeleton.size() && parent != index && states[parent] != ResolveState::Resolving) {
        start = ResolveEndpoint(parent, skeleton, headPosition, endpoints, states);
    }

    // The bone extends downward in its local frame and is oriented by the joint
    // tilt, then offset from its start point.
    const Vector3 localOffset = {0.0, -bone.length, 0.0};
    const Vector3 worldOffset = Rotate(bone.joint.tilt, localOffset);
    endpoints[index] = {
        start.x + worldOffset.x,
        start.y + worldOffset.y,
        start.z + worldOffset.z,
    };
    states[index] = ResolveState::Resolved;

    return endpoints[index];
}

vr::DriverPose_t ToDriverPose(const Vector3 &position, const Quaternion &rotation) {
    vr::DriverPose_t pose = {};

    pose.qWorldFromDriverRotation = IdentityQuaternion();
    pose.qDriverFromHeadRotation = IdentityQuaternion();
    pose.vecPosition[0] = position.x;
    pose.vecPosition[1] = position.y;
    pose.vecPosition[2] = position.z;
    pose.qRotation = ToOpenVrQuaternion(rotation);
    pose.result = vr::TrackingResult_Running_OK;
    pose.poseIsValid = true;
    pose.deviceIsConnected = true;

    return pose;
}

} // namespace

TrackerPoseList ConvertSkeletonToTrackerPoses(const Skeleton &skeleton, const Vector3 &headPosition) {
    const std::size_t count = skeleton.size();

    // World-space endpoint of every bone, resolved on demand. The order of
    // bones in the skeleton does not matter: each bone resolves its parent
    // (and the parent's parent, ...) before computing its own position, so a
    // child placed before its parent still follows that parent correctly.
    std::vector<Vector3> endpoints(count);
    std::vector<ResolveState> states(count, ResolveState::Unresolved);

    TrackerPoseList trackerPoses;
    trackerPoses.reserve(count);

    for (std::size_t index = 0; index < count; ++index) {
        const Vector3 &position = ResolveEndpoint(index, skeleton, headPosition, endpoints, states);

        TrackerPose trackerPose = {};
        trackerPose.trackerName = skeleton[index].trackerName;
        trackerPose.pose = ToDriverPose(position, skeleton[index].joint.tilt);
        trackerPoses.push_back(trackerPose);
    }

    return trackerPoses;
}

} // namespace pose_converter
