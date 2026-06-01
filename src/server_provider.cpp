#include "server_provider.hpp"

#include <array>
#include <string>

namespace
{
struct TrackerDescription
{
    const char* name;
    const char* serialNumber;
};

constexpr std::array<TrackerDescription, 6> kInitialTrackers = {{
    {"waist", "MYTRACKER_WAIST"},
    {"chest", "MYTRACKER_CHEST"},
    {"left_knee", "MYTRACKER_LEFT_KNEE"},
    {"right_knee", "MYTRACKER_RIGHT_KNEE"},
    {"left_foot", "MYTRACKER_LEFT_FOOT"},
    {"right_foot", "MYTRACKER_RIGHT_FOOT"},
}};
}

ServerProvider::ServerProvider()
{
    m_trackers.reserve(kInitialTrackers.size());

    for (const TrackerDescription& tracker : kInitialTrackers)
    {
        m_trackers.push_back(std::make_unique<TrackerDevice>(tracker.name, tracker.serialNumber));
    }
}

vr::EVRInitError ServerProvider::Init(vr::IVRDriverContext* pDriverContext)
{
    VR_INIT_SERVER_DRIVER_CONTEXT(pDriverContext);

    vr::VRDriverLog()->Log("mytracker: Init");

    for (const std::unique_ptr<TrackerDevice>& tracker : m_trackers)
    {
        const bool added = vr::VRServerDriverHost()->TrackedDeviceAdded(
            tracker->SerialNumber(),
            vr::TrackedDeviceClass_GenericTracker,
            tracker.get()
        );

        if (!added)
        {
            std::string message = "mytracker: TrackedDeviceAdded failed: ";
            message += tracker->SerialNumber();
            vr::VRDriverLog()->Log(message.c_str());
            return vr::VRInitError_Driver_Failed;
        }
    }

    return vr::VRInitError_None;
}

void ServerProvider::Cleanup()
{
    vr::VRDriverLog()->Log("mytracker: Cleanup");

    for (const std::unique_ptr<TrackerDevice>& tracker : m_trackers)
    {
        tracker->Deactivate();
    }

    VR_CLEANUP_SERVER_DRIVER_CONTEXT();
}

const char* const* ServerProvider::GetInterfaceVersions()
{
    return vr::k_InterfaceVersions;
}

void ServerProvider::RunFrame()
{
    for (const std::unique_ptr<TrackerDevice>& tracker : m_trackers)
    {
        tracker->RunFrame();
    }
}

bool ServerProvider::ShouldBlockStandbyMode()
{
    return false;
}

void ServerProvider::EnterStandby()
{
    for (const std::unique_ptr<TrackerDevice>& tracker : m_trackers)
    {
        tracker->EnterStandby();
    }
}

void ServerProvider::LeaveStandby()
{
    RunFrame();
}

bool ServerProvider::UpdateTrackerPose(std::string_view name, const vr::DriverPose_t& pose)
{
    TrackerDevice* tracker = FindTracker(name);
    if (tracker == nullptr)
    {
        return false;
    }

    tracker->UpdatePose(pose);
    return true;
}

bool ServerProvider::SetTrackerTrackingActive(std::string_view name, bool isActive)
{
    TrackerDevice* tracker = FindTracker(name);
    if (tracker == nullptr)
    {
        return false;
    }

    tracker->SetTrackingActive(isActive);
    return true;
}

bool ServerProvider::UpdateTrackerBatteryCharge(std::string_view name, float charge)
{
    TrackerDevice* tracker = FindTracker(name);
    if (tracker == nullptr)
    {
        return false;
    }

    tracker->UpdateBatteryCharge(charge);
    return true;
}

TrackerDevice* ServerProvider::FindTracker(std::string_view name)
{
    for (const std::unique_ptr<TrackerDevice>& tracker : m_trackers)
    {
        if (tracker->Name() == name)
        {
            return tracker.get();
        }
    }

    return nullptr;
}
