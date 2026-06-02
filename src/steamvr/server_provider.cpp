#include "server_provider.hpp"

#include <string>

ServerProvider::ServerProvider() {
    m_trackers.reserve(pose_converter::kTrackerDefinitions.size());

    for (const pose_converter::TrackerDefinition &tracker : pose_converter::kTrackerDefinitions) {
        m_trackers.push_back(std::make_unique<TrackerDevice>(tracker.name, tracker.serialNumber));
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

    // Temporary stub head position; the real value will come from the HMD.
    const pose_converter::Vector3 headPosition = {0.0, 1.7, 0.0};

    // Natural tilts for a relaxed standing pose. A bone extends along its local
    // -Y axis, so an identity tilt points the bone straight down: that already
    // matches a vertical spine and straight legs. The feet are the exception --
    // a standing foot is horizontal, pointing forward, so it is tilted by +90
    // degrees about the X axis, turning the bone from straight-down into the
    // forward (-Z) direction.
    const pose_converter::Quaternion kUpright = {1.0, 0.0, 0.0, 0.0};
    const pose_converter::Quaternion kFootForward = {0.70710678, 0.70710678, 0.0, 0.0};

    // Skeleton tree: the spine (chest -> waist) chains down from the head, then
    // both legs branch off the waist. Each bone references its parent by index.
    //   {trackerName, length, parentIndex, {tilt, angularVelocity}}
    constexpr std::size_t kChest = 0;
    constexpr std::size_t kWaist = 1;
    constexpr std::size_t kLeftKnee = 2;
    constexpr std::size_t kRightKnee = 3;
    pose_converter::Skeleton skeleton = {
        {"chest", 0.3, pose_converter::kNoParent, {kUpright, {}}},  // from head
        {"waist", 0.4, kChest, {kUpright, {}}},
        {"left_knee", 0.5, kWaist, {kUpright, {}}},
        {"right_knee", 0.5, kWaist, {kUpright, {}}},
        {"left_foot", 0.25, kLeftKnee, {kFootForward, {}}},
        {"right_foot", 0.25, kRightKnee, {kFootForward, {}}},
    };

    // TODO Catch not all trackers applied
    ApplySkeletonPose(skeleton, headPosition);

    return vr::VRInitError_None;
}

void ServerProvider::Cleanup() {
    vr::VRDriverLog()->Log("mytracker: Cleanup");

    for (const std::unique_ptr<TrackerDevice> &tracker : m_trackers) {
        tracker->Deactivate();
    }

    VR_CLEANUP_SERVER_DRIVER_CONTEXT();
}

const char *const *ServerProvider::GetInterfaceVersions() {
    return vr::k_InterfaceVersions;
}

void ServerProvider::RunFrame() {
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
        TrackerDevice *tracker = FindTracker(trackerPose.trackerName);
        if (tracker == nullptr) {
            appliedAllTrackers = false;
            continue;
        }

        tracker->UpdatePose(trackerPose.pose);
        // tracker->SetTrackingActive(true);
        // tracker->RunFrame();
    }

    return appliedAllTrackers;
}

TrackerDevice *ServerProvider::FindTracker(std::string_view name) {
    for (const std::unique_ptr<TrackerDevice> &tracker : m_trackers) {
        if (tracker->Name() == name) {
            return tracker.get();
        }
    }

    return nullptr;
}
