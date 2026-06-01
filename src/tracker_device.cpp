#include "tracker_device.hpp"

namespace
{
constexpr const char* kTrackingSystemName = "mytracker";
constexpr const char* kSerialNumber = "MYTRACKER_001";
constexpr const char* kModelNumber = "MyTracker Virtual Tracker";
constexpr const char* kManufacturerName = "MyTracker";
constexpr const char* kControllerType = "vive_tracker";
constexpr const char* kRenderModelName = "vr_tracker_vive_1_0";

vr::HmdQuaternion_t IdentityQuaternion()
{
    vr::HmdQuaternion_t q = {};
    q.w = 1.0;
    return q;
}
}

const char* TrackerDevice::SerialNumber()
{
    return kSerialNumber;
}

vr::EVRInitError TrackerDevice::Activate(uint32_t unObjectId)
{
    m_objectId = unObjectId;

    const vr::PropertyContainerHandle_t container =
        vr::VRProperties()->TrackedDeviceToPropertyContainer(m_objectId);

    vr::VRProperties()->SetStringProperty(container, vr::Prop_TrackingSystemName_String, kTrackingSystemName);
    vr::VRProperties()->SetStringProperty(container, vr::Prop_ModelNumber_String, kModelNumber);
    vr::VRProperties()->SetStringProperty(container, vr::Prop_SerialNumber_String, kSerialNumber);
    vr::VRProperties()->SetStringProperty(container, vr::Prop_ManufacturerName_String, kManufacturerName);
    vr::VRProperties()->SetStringProperty(container, vr::Prop_ControllerType_String, kControllerType);
    vr::VRProperties()->SetStringProperty(container, vr::Prop_RenderModelName_String, kRenderModelName);
    vr::VRProperties()->SetBoolProperty(container, vr::Prop_DeviceIsWireless_Bool, true);
    vr::VRProperties()->SetBoolProperty(container, vr::Prop_DeviceProvidesBatteryStatus_Bool, true);
    vr::VRProperties()->SetFloatProperty(container, vr::Prop_DeviceBatteryPercentage_Float, 1.0f);
    vr::VRProperties()->SetInt32Property(container, vr::Prop_ControllerRoleHint_Int32, vr::TrackedControllerRole_OptOut);

    RunFrame();
    return vr::VRInitError_None;
}

void TrackerDevice::Deactivate()
{
    m_objectId = vr::k_unTrackedDeviceIndexInvalid;
}

void TrackerDevice::EnterStandby()
{
}

void* TrackerDevice::GetComponent(const char* pchComponentNameAndVersion)
{
    (void)pchComponentNameAndVersion;
    return nullptr;
}

void TrackerDevice::DebugRequest(const char* pchRequest, char* pchResponseBuffer, uint32_t unResponseBufferSize)
{
    (void)pchRequest;

    if (pchResponseBuffer != nullptr && unResponseBufferSize > 0)
    {
        pchResponseBuffer[0] = '\0';
    }
}

vr::DriverPose_t TrackerDevice::GetPose()
{
    vr::DriverPose_t pose = {};

    pose.qWorldFromDriverRotation = IdentityQuaternion();
    pose.qDriverFromHeadRotation = IdentityQuaternion();
    pose.qRotation = IdentityQuaternion();

    pose.vecPosition[0] = 0.0;
    pose.vecPosition[1] = 1.0;
    pose.vecPosition[2] = -1.0;

    pose.result = vr::TrackingResult_Running_OK;
    pose.poseIsValid = true;
    pose.deviceIsConnected = true;

    return pose;
}

void TrackerDevice::RunFrame()
{
    if (m_objectId == vr::k_unTrackedDeviceIndexInvalid)
    {
        return;
    }

    const vr::DriverPose_t pose = GetPose();
    vr::VRServerDriverHost()->TrackedDevicePoseUpdated(m_objectId, pose, sizeof(pose));
}
