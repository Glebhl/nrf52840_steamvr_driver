#include "server_provider.hpp"

#include <cctype>
#include <cmath>
#include <string>

namespace {
// Serial link to the receiver dongle. Adjust the port to match the dongle's
// COM port; the baud must match the receiver firmware (RX_SERIAL_BAUD).
constexpr const char *kSerialPort = "COM16";
constexpr unsigned int kSerialBaud = 921600;

std::string BuildTrackerSerialNumber(std::string_view name) {
    std::string serialNumber = "MY_TRACKER_";
    serialNumber.reserve(serialNumber.size() + name.size());

    for (const char ch : name) {
        serialNumber.push_back(static_cast<char>(std::toupper(static_cast<unsigned char>(ch))));
    }

    return serialNumber;
}

bool TryGetHeadPosition(pose_converter::Vector3 &headPosition) {
    vr::TrackedDevicePose_t headPose = {};
    vr::VRServerDriverHost()->GetRawTrackedDevicePoses(0.0f, &headPose, 1);

    if (!headPose.bDeviceIsConnected || !headPose.bPoseIsValid) {
        return false;
    }

    const vr::HmdMatrix34_t &transform = headPose.mDeviceToAbsoluteTracking;
    headPosition = {
        transform.m[0][3],
        transform.m[1][3],
        transform.m[2][3],
    };
    return true;
}

// Rotation part of a SteamVR pose matrix as a quaternion (standard trace method).
pose_converter::Quaternion HmdMatrixToQuaternion(const vr::HmdMatrix34_t &m) {
    pose_converter::Quaternion q;
    const double trace = m.m[0][0] + m.m[1][1] + m.m[2][2];
    if (trace > 0.0) {
        const double s = std::sqrt(trace + 1.0) * 2.0; // s = 4 * q.w
        q.w = 0.25 * s;
        q.x = (m.m[2][1] - m.m[1][2]) / s;
        q.y = (m.m[0][2] - m.m[2][0]) / s;
        q.z = (m.m[1][0] - m.m[0][1]) / s;
    } else if (m.m[0][0] > m.m[1][1] && m.m[0][0] > m.m[2][2]) {
        const double s = std::sqrt(1.0 + m.m[0][0] - m.m[1][1] - m.m[2][2]) * 2.0; // s = 4 * q.x
        q.w = (m.m[2][1] - m.m[1][2]) / s;
        q.x = 0.25 * s;
        q.y = (m.m[0][1] + m.m[1][0]) / s;
        q.z = (m.m[0][2] + m.m[2][0]) / s;
    } else if (m.m[1][1] > m.m[2][2]) {
        const double s = std::sqrt(1.0 + m.m[1][1] - m.m[0][0] - m.m[2][2]) * 2.0; // s = 4 * q.y
        q.w = (m.m[0][2] - m.m[2][0]) / s;
        q.x = (m.m[0][1] + m.m[1][0]) / s;
        q.y = 0.25 * s;
        q.z = (m.m[1][2] + m.m[2][1]) / s;
    } else {
        const double s = std::sqrt(1.0 + m.m[2][2] - m.m[0][0] - m.m[1][1]) * 2.0; // s = 4 * q.z
        q.w = (m.m[1][0] - m.m[0][1]) / s;
        q.x = (m.m[0][2] + m.m[2][0]) / s;
        q.y = (m.m[1][2] + m.m[2][1]) / s;
        q.z = 0.25 * s;
    }
    return q;
}

bool TryGetHeadOrientation(pose_converter::Quaternion &orientation) {
    vr::TrackedDevicePose_t headPose = {};
    vr::VRServerDriverHost()->GetRawTrackedDevicePoses(0.0f, &headPose, 1);

    if (!headPose.bDeviceIsConnected || !headPose.bPoseIsValid) {
        return false;
    }

    orientation = HmdMatrixToQuaternion(headPose.mDeviceToAbsoluteTracking);
    return true;
}
} // namespace

ServerProvider::ServerProvider() {
    m_trackers.reserve(pose_converter::kTrackerCount);

    for (const pose_converter::TrackerDefinition &tracker : pose_converter::kTrackerDefinitions) {
        const std::string serialNumber = BuildTrackerSerialNumber(tracker.name);
        m_trackers.push_back(std::make_unique<TrackerDevice>(tracker.name, serialNumber.c_str()));
    }
}

vr::EVRInitError ServerProvider::Init(vr::IVRDriverContext *pDriverContext) {
    VR_INIT_SERVER_DRIVER_CONTEXT(pDriverContext);

    vr::VRDriverLog()->Log("mytracker: Init");

    for (const std::unique_ptr<TrackerDevice> &tracker : m_trackers) {
        const bool added = vr::VRServerDriverHost()->TrackedDeviceAdded(
            tracker->SerialNumber(),
            vr::TrackedDeviceClass_GenericTracker,
            tracker.get());

        if (!added) {
            std::string message = "mytracker: TrackedDeviceAdded failed: ";
            message += tracker->SerialNumber();
            vr::VRDriverLog()->Log(message.c_str());
            return vr::VRInitError_Driver_Failed;
        }
    }

    // Standing-pose tilts
    const pose_converter::Quaternion kUpright = {1.0, 0.0, 0.0, 0.0};
    const pose_converter::Quaternion kLeftLeg = {0.99144486, 0.0, 0.0, -0.13052619};
    const pose_converter::Quaternion kRightLeg = {0.99144486, 0.0, 0.0, 0.13052619};

    // Stub skeleton
    constexpr std::size_t kChest = 0;
    constexpr std::size_t kWaist = 1;
    constexpr std::size_t kLeftKnee = 2;
    constexpr std::size_t kRightKnee = 3;
    m_skeleton = {
        {pose_converter::FindTrackerIndexByName("chest").value(), 0.3, pose_converter::kNoParent, {kUpright, {}}},
        {pose_converter::FindTrackerIndexByName("waist").value(), 0.4, kChest, {kUpright, {}}},
        {pose_converter::FindTrackerIndexByName("left_knee").value(), 0.5, kWaist, {kLeftLeg, {}}},
        {pose_converter::FindTrackerIndexByName("right_knee").value(), 0.5, kWaist, {kRightLeg, {}}},
        {pose_converter::FindTrackerIndexByName("left_foot").value(), 0.5, kLeftKnee, {kUpright, {}}},
        {pose_converter::FindTrackerIndexByName("right_foot").value(), 0.5, kRightKnee, {kUpright, {}}},
    };

    // Bridge the receiver dongle's serial stream into the trackers. If the port
    // can't be opened we still load — the trackers just hold their stub pose.
    m_serialReader = std::make_unique<serial::SerialReader>(
        kSerialPort, kSerialBaud,
        [this](const serial::RadioPacket &packet) { OnSerialPacket(packet); });

    if (m_serialReader->Start()) {
        vr::VRDriverLog()->Log("mytracker: serial reader started");
    } else {
        vr::VRDriverLog()->Log("mytracker: failed to open serial port; trackers will not move");
    }

    return vr::VRInitError_None;
}

void ServerProvider::Cleanup() {
    vr::VRDriverLog()->Log("mytracker: Cleanup");

    // Stop the reader first so no packet callback fires during teardown.
    m_serialReader.reset();

    for (const std::unique_ptr<TrackerDevice> &tracker : m_trackers) {
        tracker->Deactivate();
    }

    VR_CLEANUP_SERVER_DRIVER_CONTEXT();
}

const char *const *ServerProvider::GetInterfaceVersions() {
    return vr::k_InterfaceVersions;
}

void ServerProvider::RunFrame() {
    UpdateSkeletonFromInputs();

    // Filter pipeline: the raw skeleton flows through each stage in order, every
    // filter refining the bone tilts in place before the next one runs.
    m_yawCorrectionFilter.Apply(m_skeleton);
    m_mountOffsetFilter.Apply(m_skeleton);

    pose_converter::Vector3 headPosition;
    if (TryGetHeadPosition(headPosition)) {
        // TODO: handle the case where not all trackers were applied.
        ApplySkeletonPose(m_skeleton, headPosition);
    }

    for (const std::unique_ptr<TrackerDevice> &tracker : m_trackers) {
        tracker->RunFrame();
    }
}

bool ServerProvider::ShouldBlockStandbyMode() {
    return false;
}

void ServerProvider::EnterStandby() {
    for (const std::unique_ptr<TrackerDevice> &tracker : m_trackers) {
        tracker->EnterStandby();
    }
}

void ServerProvider::LeaveStandby() {
    RunFrame();
}

bool ServerProvider::UpdateTrackerPose(std::string_view name, const vr::DriverPose_t &pose) {
    TrackerDevice *tracker = FindTracker(name);
    if (tracker == nullptr) {
        return false;
    }

    tracker->UpdatePose(pose);
    return true;
}

bool ServerProvider::SetTrackerTrackingActive(std::string_view name, bool isActive) {
    TrackerDevice *tracker = FindTracker(name);
    if (tracker == nullptr) {
        return false;
    }

    tracker->SetTrackingActive(isActive);
    return true;
}

bool ServerProvider::UpdateTrackerBatteryCharge(std::string_view name, float charge) {
    TrackerDevice *tracker = FindTracker(name);
    if (tracker == nullptr) {
        return false;
    }

    tracker->UpdateBatteryCharge(charge);
    return true;
}

bool ServerProvider::ApplySkeletonPose(const pose_converter::Skeleton &skeleton, const pose_converter::Vector3 &headPosition) {
    const pose_converter::TrackerPoseList trackerPoses =
        pose_converter::ConvertSkeletonToTrackerPoses(skeleton, headPosition);

    bool appliedAllTrackers = true;
    for (const pose_converter::TrackerPose &trackerPose : trackerPoses) {
        TrackerDevice *tracker = TrackerAt(trackerPose.trackerIndex);
        if (tracker == nullptr) {
            appliedAllTrackers = false;
            continue;
        }

        tracker->UpdatePose(trackerPose.pose);
    }

    return appliedAllTrackers;
}

void ServerProvider::OnSerialPacket(const serial::RadioPacket &packet) {
    // Resolve which tracker this transmitter drives (fixed assignment for now).
    pose_converter::TrackerIndex trackerIndex = pose_converter::kInvalidTrackerIndex;
    for (const pose_converter::TrackerAssignment &assignment : pose_converter::kTrackerAssignments) {
        if (assignment.devId == packet.devId) {
            trackerIndex = assignment.trackerIndex;
            break;
        }
    }
    if (trackerIndex >= m_trackerInputs.size()) {
        return; // unknown transmitter
    }

    // Only orientation packets feed the skeleton today. Other payload types
    // (e.g. a battery-only packet) will be dispatched from here later.
    if (!packet.Has(serial::kFlagQuat)) {
        return;
    }

    // The transmitter reports orientation in its body frame (X forward, Y right,
    // Z down); convert it into SteamVR's frame before it drives a bone.
    const pose_converter::Quaternion sensorOrientation = {
        packet.quat[0], packet.quat[1], packet.quat[2], packet.quat[3],
    };
    const pose_converter::Quaternion orientation =
        pose_converter::SensorOrientationToSteamVr(sensorOrientation);

    std::lock_guard<std::mutex> lock(m_inputMutex);
    TrackerInput &input = m_trackerInputs[trackerIndex];
    input.orientation = orientation;
    input.hasData = true;
}

void ServerProvider::ResetYaw() {
    // Sample the HMD heading, then hand each tracker's current raw orientation to
    // the yaw filter so it can capture a correction that faces them that way.
    pose_converter::Quaternion hmdOrientation;
    if (!TryGetHeadOrientation(hmdOrientation)) {
        return;
    }
    const double hmdYaw = pose_converter::YawAngleAboutUp(hmdOrientation);

    std::lock_guard<std::mutex> lock(m_inputMutex);
    for (pose_converter::TrackerIndex index = 0; index < m_trackerInputs.size(); ++index) {
        const TrackerInput &input = m_trackerInputs[index];
        if (!input.hasData) {
            continue;
        }
        m_yawCorrectionFilter.CaptureReference(index, input.orientation, hmdYaw);
    }
}

void ServerProvider::UpdateSkeletonFromInputs() {
    std::lock_guard<std::mutex> lock(m_inputMutex);

    for (pose_converter::Bone &bone : m_skeleton) {
        if (bone.trackerIndex >= m_trackerInputs.size()) {
            continue;
        }

        const TrackerInput &input = m_trackerInputs[bone.trackerIndex];
        if (input.hasData) {
            bone.joint.tilt = input.orientation; // raw; refined by the filter pipeline
        }
    }
}

TrackerDevice *ServerProvider::FindTracker(std::string_view name) {
    for (const std::unique_ptr<TrackerDevice> &tracker : m_trackers) {
        if (tracker->Name() == name) {
            return tracker.get();
        }
    }

    return nullptr;
}

TrackerDevice *ServerProvider::TrackerAt(pose_converter::TrackerIndex index) {
    if (index >= m_trackers.size()) {
        return nullptr;
    }

    return m_trackers[index].get();
}
