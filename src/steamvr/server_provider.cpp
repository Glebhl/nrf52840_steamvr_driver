#include "server_provider.hpp"

#include "../config/json_config.hpp"
#include <array>
#include <chrono>
#include <cctype>
#include <cmath>
#include <exception>
#include <limits>
#include <stdexcept>
#include <string>

namespace {
// Serial link to the receiver dongle. Adjust the port to match the dongle's
// COM port; the baud must match the receiver firmware (RX_SERIAL_BAUD).
constexpr const char *kSerialPort = "COM16";
constexpr unsigned int kSerialBaud = 921600;
constexpr std::string_view kYawResetTrackerName = "chest";
constexpr std::string_view kFullResetTrackerName = "right_knee";
constexpr auto kYawResetDoubleClickDelay = std::chrono::seconds(1);
constexpr auto kFullResetDoubleClickDelay = std::chrono::seconds(3);

std::string ResolveConfigPath() {
    constexpr const char *kConfigResourceName = "{mytracker}/config.json";
    constexpr const char *kDriverResourceDirectory = "";

    vr::IVRResources *resources = vr::VRResources();
    if (resources == nullptr) {
        throw std::runtime_error("VRResources is unavailable");
    }

    std::array<char, 4096> path = {};
    const uint32_t required = resources->GetResourceFullPath(
        kConfigResourceName,
        kDriverResourceDirectory,
        path.data(),
        static_cast<uint32_t>(path.size()));

    if (required == 0) {
        throw std::runtime_error("Cannot resolve config resource path");
    }
    if (required > path.size()) {
        throw std::runtime_error("Config resource path is too long");
    }

    return path.data();
}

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

uint32_t ParseDevId(const std::string &text) {
    std::size_t parsed = 0;
    const unsigned long value = std::stoul(text, &parsed, 0);
    if (parsed != text.size() || value > std::numeric_limits<uint32_t>::max()) {
        throw std::runtime_error("Invalid tracker devId: " + text);
    }

    return static_cast<uint32_t>(value);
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

ServerProvider::ServerProvider() = default;

vr::EVRInitError ServerProvider::Init(vr::IVRDriverContext *pDriverContext) {
    VR_INIT_SERVER_DRIVER_CONTEXT(pDriverContext);

    vr::VRDriverLog()->Log("mytracker: Init");

    try {
        config::load(ResolveConfigPath());
    } catch (const std::exception &e) {
        std::string message = "mytracker: failed to load config: ";
        message += e.what();
        vr::VRDriverLog()->Log(message.c_str());
        return vr::VRInitError_Driver_Failed;
    }

    CreateSkeleton();
    CreateTrackerAssignments();
    m_doubleClickFilter.SetDoubleClickHandler(
        [this](pose_converter::TrackerIndex trackerIndex, std::string_view trackerName) {
            HandleTrackerDoubleClick(trackerIndex, trackerName);
        });

    m_trackerInputs.resize(m_skeleton.size());
    m_trackers.reserve(m_skeleton.size());
    for (const pose_converter::Bone &bone : m_skeleton) {
        const std::string serialNumber = BuildTrackerSerialNumber(bone.trackerName);
        m_trackers.push_back(std::make_unique<TrackerDevice>(bone.trackerName, serialNumber));
    }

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

void ServerProvider::CreateSkeleton() {
    // Standing-pose tilts
    const auto skeletonConfig = config::get().skeleton;

    m_skeleton.reserve(skeletonConfig.size());

    for (const config::SkeletonPart &skeletonPart : skeletonConfig) {
        m_skeleton.push_back({
            skeletonPart.trackerName,
            0,
            skeletonPart.length,
            skeletonPart.parentOffset,
            0,
            {{}, {}, {}},
        });
    }

    for (size_t boneIndex = 0; boneIndex < m_skeleton.size(); ++boneIndex) {
        m_skeleton[boneIndex].trackerIndex = pose_converter::FindTrackerIndexByName(
            m_skeleton, skeletonConfig[boneIndex].trackerName
        ).value();

        m_skeleton[boneIndex].parentIndex = pose_converter::FindTrackerIndexByName(
            m_skeleton, skeletonConfig[boneIndex].parent.value_or("N/A")
        ).value_or(pose_converter::kNoParent);
    }
}

void ServerProvider::CreateTrackerAssignments() {
    m_trackerAssignments.clear();
    m_trackerAssignments.reserve(config::get().trackers.size());

    for (const config::TrackerConfig &tracker : config::get().trackers) {
        const std::optional<pose_converter::TrackerIndex> trackerIndex =
            pose_converter::FindTrackerIndexByName(m_skeleton, tracker.name);
        if (!trackerIndex) {
            throw std::runtime_error("Tracker assignment references unknown tracker: " + tracker.name);
        }

        const uint32_t devId = ParseDevId(tracker.devId);
        const bool inserted = m_trackerAssignments.emplace(devId, *trackerIndex).second;
        if (!inserted) {
            throw std::runtime_error("Duplicate tracker devId: " + tracker.devId);
        }
    }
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
    ApplyPendingTrackerDoubleClick();

    // Filter pipeline: the raw skeleton flows through each stage in order, every
    // filter refining the bone tilts in place before the next one runs.
    m_doubleClickFilter.Apply(m_skeleton);
    m_yawCorrectionFilter.Apply(m_skeleton);
    m_mountOffsetFilter.Apply(m_skeleton);
    m_fullResetFilter.Apply(m_skeleton);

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
    pose_converter::ConvertSkeletonToTrackerPoses(skeleton, headPosition, m_conversionWorkspace, m_trackerPoses);

    bool appliedAllTrackers = true;
    for (const pose_converter::TrackerPose &trackerPose : m_trackerPoses) {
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
    const auto assignment = m_trackerAssignments.find(packet.devId);
    if (assignment == m_trackerAssignments.end() || assignment->second >= m_trackerInputs.size()) {
        return; // unknown transmitter
    }

    std::lock_guard<std::mutex> lock(m_inputMutex);
    TrackerInput &input = m_trackerInputs[assignment->second];
    if (packet.Has(serial::kFlagQuat)) {
        // The transmitter reports orientation in its body frame (X forward, Y right,
        // Z down); convert it into SteamVR's frame before it drives a bone.
        const pose_converter::Quaternion sensorOrientation = {
            packet.quat[0], packet.quat[1], packet.quat[2], packet.quat[3],
        };
        input.orientation = pose_converter::SensorOrientationToSteamVr(sensorOrientation);
    }
    if (packet.Has(serial::kFlagAccel)) {
        input.linearAcceleration = {packet.accel[0], packet.accel[1], packet.accel[2]};
    }
    if (packet.Has(serial::kFlagGyro)) {
        input.angularVelocity = {packet.gyro[0], packet.gyro[1], packet.gyro[2]};
    }
}

void ServerProvider::HandleTrackerDoubleClick(pose_converter::TrackerIndex,
                                              std::string_view trackerName) {
    if (trackerName == kYawResetTrackerName) {
        m_pendingDoubleClickAction = PendingDoubleClickAction::ResetYaw;
        m_pendingDoubleClickAt = std::chrono::steady_clock::now() + kYawResetDoubleClickDelay;
    } else if (trackerName == kFullResetTrackerName) {
        m_pendingDoubleClickAction = PendingDoubleClickAction::FullReset;
        m_pendingDoubleClickAt = std::chrono::steady_clock::now() + kFullResetDoubleClickDelay;
    }
}

void ServerProvider::ApplyPendingTrackerDoubleClick() {
    if (m_pendingDoubleClickAction == PendingDoubleClickAction::None ||
        std::chrono::steady_clock::now() < m_pendingDoubleClickAt) {
        return;
    }

    const PendingDoubleClickAction action = m_pendingDoubleClickAction;
    m_pendingDoubleClickAction = PendingDoubleClickAction::None;
    m_pendingDoubleClickAt = {};

    if (action == PendingDoubleClickAction::ResetYaw) {
        ResetYaw();
    } else if (action == PendingDoubleClickAction::FullReset) {
        FullReset();
    }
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
        const pose_converter::Quaternion mount = filters::MountOffsetFilter::MountRotationFor(m_skeleton, index);
        const pose_converter::Quaternion mountedOrientation =
            pose_converter::Multiply(input.orientation, pose_converter::Conjugate(mount));
        m_yawCorrectionFilter.CaptureReference(index, mountedOrientation, hmdYaw);
    }
}

void ServerProvider::FullReset() {
    std::lock_guard<std::mutex> lock(m_inputMutex);

    pose_converter::Skeleton resetSkeleton = m_skeleton;
    for (pose_converter::Bone &bone : resetSkeleton) {
        if (bone.trackerIndex >= m_trackerInputs.size()) {
            continue;
        }

        bone.joint.tilt = m_trackerInputs[bone.trackerIndex].orientation;
    }

    m_yawCorrectionFilter.Apply(resetSkeleton);
    m_mountOffsetFilter.Apply(resetSkeleton);

    for (const pose_converter::Bone &bone : resetSkeleton) {
        if (bone.trackerIndex >= m_trackerInputs.size()) {
            continue;
        }

        m_fullResetFilter.CaptureReference(bone.trackerIndex, bone.joint.tilt, {});
    }
}

void ServerProvider::UpdateSkeletonFromInputs() {
    std::lock_guard<std::mutex> lock(m_inputMutex);

    for (pose_converter::Bone &bone : m_skeleton) {
        if (bone.trackerIndex >= m_trackerInputs.size()) {
            continue;
        }

        const TrackerInput &input = m_trackerInputs[bone.trackerIndex];
        bone.joint.tilt = input.orientation; // raw; refined by the filter pipeline
        bone.joint.linearAcceleration = input.linearAcceleration;
        bone.joint.angularVelocity = input.angularVelocity;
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
