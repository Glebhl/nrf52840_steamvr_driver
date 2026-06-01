#pragma once

#include <openvr_driver.h>

class TrackerDevice : public vr::ITrackedDeviceServerDriver
{
public:
    static const char* SerialNumber();

    vr::EVRInitError Activate(uint32_t unObjectId) override;
    void Deactivate() override;
    void EnterStandby() override;
    void* GetComponent(const char* pchComponentNameAndVersion) override;
    void DebugRequest(const char* pchRequest, char* pchResponseBuffer, uint32_t unResponseBufferSize) override;
    vr::DriverPose_t GetPose() override;

    void RunFrame();

private:
    uint32_t m_objectId = vr::k_unTrackedDeviceIndexInvalid;
};
