#include "tracker_device.hpp"

#include <algorithm>

namespace {
// VIVE tracker properties.
constexpr const char *kTrackingSystemName = "lighthouse";
constexpr const char *kModelNumber = "VIVE Tracker MV";
constexpr const char *kManufacturerName = "HTC";
constexpr const char *kControllerType = "vive_tracker";
constexpr const char *kRenderModelName = "{htc}vr_tracker_vive_1_0";

vr::HmdQuaternion_t IdentityQuaternion() {
    vr::HmdQuaternion_t q = {};
    q.w = 1.0;
    return q;
}

vr::DriverPose_t DefaultPose() {
    vr::DriverPose_t pose = {};

    pose.qWorldFromDriverRotation = IdentityQuaternion();
    pose.qDriverFromHeadRotation = IdentityQuaternion();
    pose.qRotation = IdentityQuaternion();
    pose.result = vr::TrackingResult_Uninitialized;
    pose.poseIsValid = false;
    pose.deviceIsConnected = false;

    return pose;
}
} // namespace

TrackerDevice::TrackerDevice(std::string_view name, std::string_view serialNumber)
    : m_name(name),
      m_serialNumber(serialNumber),
      m_pose(DefaultPose()) {
}

const char *TrackerDevice::Name() const {
    return m_name.c_str();
}

const char *TrackerDevice::SerialNumber() const {
    return m_serialNumber.c_str();
}

vr::EVRInitError TrackerDevice::Activate(uint32_t unObjectId) {
    m_objectId = unObjectId;

    const vr::PropertyContainerHandle_t container =
        vr::VRProperties()->TrackedDeviceToPropertyContainer(m_objectId);

    vr::VRProperties()->SetStringProperty(container, vr::Prop_TrackingSystemName_String, kTrackingSystemName);
    vr::VRProperties()->SetStringProperty(container, vr::Prop_ModelNumber_String, kModelNumber);
    vr::VRProperties()->SetStringProperty(container, vr::Prop_SerialNumber_String, m_serialNumber.c_str());
    vr::VRProperties()->SetStringProperty(container, vr::Prop_ManufacturerName_String, kManufacturerName);
    vr::VRProperties()->SetStringProperty(container, vr::Prop_ControllerType_String, kControllerType);
    vr::VRProperties()->SetStringProperty(container, vr::Prop_RenderModelName_String, kRenderModelName);
    vr::VRProperties()->SetBoolProperty(container, vr::Prop_DeviceIsWireless_Bool, true);
    vr::VRProperties()->SetBoolProperty(container, vr::Prop_DeviceProvidesBatteryStatus_Bool, true);
    vr::VRProperties()->SetFloatProperty(container, vr::Prop_DeviceBatteryPercentage_Float, m_batteryCharge);
    vr::VRProperties()->SetInt32Property(container, vr::Prop_ControllerRoleHint_Int32, vr::TrackedControllerRole_OptOut);
    m_lastPublishedBatteryCharge = m_batteryCharge;

    RunFrame();
    return vr::VRInitError_None;
}

void TrackerDevice::Deactivate() {
    m_objectId = vr::k_unTrackedDeviceIndexInvalid;
}

void TrackerDevice::EnterStandby() {
}

void *TrackerDevice::GetComponent(const char *pchComponentNameAndVersion) {
    (void)pchComponentNameAndVersion;
    return nullptr;
}

void TrackerDevice::DebugRequest(const char *pchRequest, char *pchResponseBuffer, uint32_t unResponseBufferSize) {
    (void)pchRequest;

    if (pchResponseBuffer != nullptr && unResponseBufferSize > 0) {
        pchResponseBuffer[0] = '\0';
    }
}

vr::DriverPose_t TrackerDevice::GetPose() {
    std::lock_guard<std::mutex> lock(m_stateMutex);

    vr::DriverPose_t pose = m_pose;
    pose.deviceIsConnected = m_isTrackingActive;
    pose.poseIsValid = m_isTrackingActive;
    pose.result = m_isTrackingActive
                      ? vr::TrackingResult_Running_OK
                      : vr::TrackingResult_Uninitialized;

    return pose;
}

void TrackerDevice::UpdatePose(const vr::DriverPose_t &pose) {
    std::lock_guard<std::mutex> lock(m_stateMutex);
    m_pose = pose;
}

void TrackerDevice::SetTrackingActive(bool isActive) {
    std::lock_guard<std::mutex> lock(m_stateMutex);
    m_isTrackingActive = isActive;
}

void TrackerDevice::UpdateBatteryCharge(float charge) {
    std::lock_guard<std::mutex> lock(m_stateMutex);
    m_batteryCharge = std::clamp(charge, 0.0f, 1.0f);
}

void TrackerDevice::RunFrame() {
    if (m_objectId == vr::k_unTrackedDeviceIndexInvalid) {
        return;
    }

    UpdateTrackerPose();
    UpdateBatteryProperty();
}

void TrackerDevice::UpdateTrackerPose() {
    const vr::DriverPose_t pose = GetPose();
    vr::VRServerDriverHost()->TrackedDevicePoseUpdated(m_objectId, pose, sizeof(pose));
}

void TrackerDevice::UpdateBatteryProperty() {
    const float batteryCharge = [this]() {
        std::lock_guard<std::mutex> lock(m_stateMutex);
        return m_batteryCharge;
    }();

    if (batteryCharge == m_lastPublishedBatteryCharge) {
        return;
    }

    const vr::PropertyContainerHandle_t container =
        vr::VRProperties()->TrackedDeviceToPropertyContainer(m_objectId);

    vr::VRProperties()->SetFloatProperty(container, vr::Prop_DeviceBatteryPercentage_Float, batteryCharge);
    m_lastPublishedBatteryCharge = batteryCharge;
}
