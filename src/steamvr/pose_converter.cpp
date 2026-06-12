#include "pose_converter.hpp"

#include <algorithm>
#include <cmath>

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

const Vector3 &ResolveEndpoint(std::size_t index, const Skeleton &skeleton, const Vector3 &headPosition,
                               std::vector<Vector3> &endpoints, std::vector<ResolveState> &states) {
    if (states[index] == ResolveState::Resolved) {
        return endpoints[index];
    }

    const Bone &bone = skeleton[index];
    states[index] = ResolveState::Resolving;

    // Start at the parent's endpoint, or the head for a root / invalid / cyclic parent.
    // parentOffset moves the child joint away from that endpoint, e.g. from the
    // pelvis center to the left/right hip socket.
    Vector3 start = headPosition;
    const std::size_t parent = bone.parentIndex;
    if (parent < skeleton.size() && parent != index && states[parent] != ResolveState::Resolving) {
        start = ResolveEndpoint(parent, skeleton, headPosition, endpoints, states);
        const Vector3 parentOffset = Rotate(skeleton[parent].joint.tilt, bone.parentOffset);
        start = {
            start.x + parentOffset.x,
            start.y + parentOffset.y,
            start.z + parentOffset.z,
        };
    }

    // The bone points along local -Y, rotated by the joint tilt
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

std::optional<TrackerIndex> FindTrackerIndexByName(Skeleton &skeleton, std::string_view name) {
    for (TrackerIndex index = 0; index < skeleton.size(); ++index) {
        if (std::string_view(skeleton[index].trackerName) == name) {
            return index;
        }
    }

    return std::nullopt;
}

Quaternion Multiply(const Quaternion &a, const Quaternion &b) {
    return {
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
    };
}

Quaternion Conjugate(const Quaternion &q) {
    return {q.w, -q.x, -q.y, -q.z};
}

Quaternion QuaternionFromEuler(double pitchDeg, double yawDeg, double rollDeg) {
    constexpr double kDegToRad = 3.14159265358979323846 / 180.0;

    // Per-axis quaternions: rotation by theta about a unit axis n is
    // (cos(theta/2), n * sin(theta/2)).
    const double hp = pitchDeg * kDegToRad * 0.5;
    const double hy = yawDeg * kDegToRad * 0.5;
    const double hr = rollDeg * kDegToRad * 0.5;

    const Quaternion pitch = {std::cos(hp), std::sin(hp), 0.0, 0.0}; // about +X
    const Quaternion yaw = {std::cos(hy), 0.0, std::sin(hy), 0.0};   // about +Y
    const Quaternion roll = {std::cos(hr), 0.0, 0.0, std::sin(hr)};  // about +Z

    // Applied yaw -> pitch -> roll (roll is the innermost / first rotation).
    return Multiply(yaw, Multiply(pitch, roll));
}

double YawAngleAboutUp(const Quaternion &orientation) {
    // Project the forward axis (-Z) onto the horizontal (X-Z) plane and measure
    // its angle about +Y. Degenerate only when forward points straight up/down.
    const Vector3 forward = Rotate(orientation, {0.0, 0.0, -1.0});
    return std::atan2(-forward.x, -forward.z);
}

Quaternion YawAboutUp(double yawRad) {
    const double half = yawRad * 0.5;
    return {std::cos(half), 0.0, std::sin(half), 0.0}; // about +Y
}

Quaternion SensorOrientationToSteamVr(const Quaternion &sensor) {
    // Basis change b (sensor axes -> SteamVR axes):
    //   sensor +X (forward) -> SteamVR -Z (forward)
    //   sensor +Y (right)   -> SteamVR +X (right)
    //   sensor +Z (down)    -> SteamVR -Y (down)
    // Re-expressing the rotation in the new basis is the similarity transform
    // q' = b * q * conj(b).
    constexpr Quaternion kBasis = {0.5, 0.5, 0.5, -0.5};
    constexpr Quaternion kBasisConj = {0.5, -0.5, -0.5, 0.5};
    return Multiply(Multiply(kBasis, sensor), kBasisConj);
}

void ConvertSkeletonToTrackerPoses(const Skeleton &skeleton, const Vector3 &headPosition,
                                   ConversionWorkspace &workspace, TrackerPoseList &trackerPoses) {
    const std::size_t count = skeleton.size();
    // Endpoints resolved on demand; a bone resolves its parent first, so bone
    // order in the skeleton is irrelevant
    workspace.endpoints.resize(count);
    workspace.states.resize(count);
    std::fill(workspace.states.begin(), workspace.states.end(), ResolveState::Unresolved);

    trackerPoses.clear();
    trackerPoses.reserve(count);

    for (std::size_t index = 0; index < count; ++index) {
        const Vector3 &endpoint = ResolveEndpoint(index, skeleton, headPosition, workspace.endpoints, workspace.states);
        const Bone &bone = skeleton[index];

        TrackerPose trackerPose = {};
        trackerPose.trackerIndex = bone.trackerIndex;
        trackerPose.pose = ToDriverPose(endpoint, bone.joint.tilt);
        trackerPoses.push_back(trackerPose);
    }
}

} // namespace pose_converter
