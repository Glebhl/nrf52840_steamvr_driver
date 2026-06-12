#pragma once

#include <openvr_driver.h>

#include <mutex>
#include <string>
#include <string_view>

// A tracker object
class TrackerDevice : public vr::ITrackedDeviceServerDriver {
  public:
    TrackerDevice(std::string_view name, std::string_view serialNumber);

    const char *Name() const;
    const char *SerialNumber() const;

    // ITrackedDeviceServerDriver interface
    vr::EVRInitError Activate(uint32_t unObjectId) override;
    void Deactivate() override;
    void EnterStandby() override;
    void *GetComponent(const char *pchComponentNameAndVersion) override;
    void DebugRequest(const char *pchRequest, char *pchResponseBuffer, uint32_t unResponseBufferSize) override;
    vr::DriverPose_t GetPose() override;

    // State updates for threading
    void UpdatePose(const vr::DriverPose_t &pose);
    void SetTrackingActive(bool isActive);
    void UpdateBatteryCharge(float charge);
    
    void RunFrame();

  private:
    void UpdateTrackerPose();
    void UpdateBatteryProperty();

    std::string m_name;
    std::string m_serialNumber;
    uint32_t m_objectId = vr::k_unTrackedDeviceIndexInvalid;
    vr::DriverPose_t m_pose;
    bool m_isTrackingActive = true;
    float m_batteryCharge = 0.0f;
    float m_lastPublishedBatteryCharge = -1.0f;
    mutable std::mutex m_stateMutex;
};
