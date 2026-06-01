#include "server_provider.hpp"

vr::EVRInitError ServerProvider::Init(vr::IVRDriverContext* pDriverContext)
{
    VR_INIT_SERVER_DRIVER_CONTEXT(pDriverContext);

    vr::VRDriverLog()->Log("mytracker: Init");

    const bool added = vr::VRServerDriverHost()->TrackedDeviceAdded(
        TrackerDevice::SerialNumber(),
        vr::TrackedDeviceClass_GenericTracker,
        &m_tracker
    );

    if (!added)
    {
        vr::VRDriverLog()->Log("mytracker: TrackedDeviceAdded failed");
        return vr::VRInitError_Driver_Failed;
    }

    return vr::VRInitError_None;
}

void ServerProvider::Cleanup()
{
    vr::VRDriverLog()->Log("mytracker: Cleanup");
    m_tracker.Deactivate();
    VR_CLEANUP_SERVER_DRIVER_CONTEXT();
}

const char* const* ServerProvider::GetInterfaceVersions()
{
    return vr::k_InterfaceVersions;
}

void ServerProvider::RunFrame()
{
    m_tracker.RunFrame();
}

bool ServerProvider::ShouldBlockStandbyMode()
{
    return false;
}

void ServerProvider::EnterStandby()
{
    m_tracker.EnterStandby();
}

void ServerProvider::LeaveStandby()
{
    m_tracker.RunFrame();
}
