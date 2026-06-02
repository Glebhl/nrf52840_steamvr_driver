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

    pose_converter::SkeletonPose skeleton = {};

    skeleton[0].position = {0.0, 1.0, 0.0};    // waist
    skeleton[1].position = {0.0, 1.4, 0.0};    // chest
    skeleton[2].position = {-0.2, 0.6, 0.0};   // left_knee
    skeleton[3].position = {0.2, 0.6, 0.0};    // right_knee
    skeleton[4].position = {-0.2, 0.05, 0.0};  // left_foot
    skeleton[5].position = {0.2, 0.05, 0.0};   // right_foot

    for (pose_converter::SkeletonJoint &joint : skeleton) {
        joint.rotation = {1.0, 0.0, 0.0, 0.0};
        joint.isTracked = true;
    }

    ApplySkeletonPose(skeleton);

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

bool ServerProvider::ApplySkeletonPose(const pose_converter::SkeletonPose &skeleton) {
    const pose_converter::TrackerPoseList trackerPoses =
        pose_converter::ConvertSkeletonToTrackerPoses(skeleton);

    bool appliedAllTrackers = true;
    for (const pose_converter::TrackerPose &trackerPose : trackerPoses) {
        TrackerDevice *tracker = FindTracker(trackerPose.trackerName);
        if (tracker == nullptr) {
            appliedAllTrackers = false;
            continue;
        }

        tracker->UpdatePose(trackerPose.pose);
        tracker->SetTrackingActive(trackerPose.isTracked);
        tracker->RunFrame();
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
