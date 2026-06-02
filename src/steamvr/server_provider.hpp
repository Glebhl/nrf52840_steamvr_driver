#pragma once

#include <openvr_driver.h>

#include <memory>
#include <string_view>
#include <vector>

#include "pose_converter.hpp"
#include "tracker_device.hpp"

class ServerProvider : public vr::IServerTrackedDeviceProvider {
  public:
    ServerProvider();

    vr::EVRInitError Init(vr::IVRDriverContext *pDriverContext) override;

    void Cleanup() override;
    const char *const *GetInterfaceVersions() override;
    void RunFrame() override;
    bool ShouldBlockStandbyMode() override;
    void EnterStandby() override;
    void LeaveStandby() override;

    bool UpdateTrackerPose(std::string_view name, const vr::DriverPose_t &pose);
    bool SetTrackerTrackingActive(std::string_view name, bool isActive);
    bool UpdateTrackerBatteryCharge(std::string_view name, float charge);
    bool ApplySkeletonPose(const pose_converter::Skeleton &skeleton, const pose_converter::Vector3 &headPosition);

  private:
    TrackerDevice *FindTracker(std::string_view name);

    std::vector<std::unique_ptr<TrackerDevice>> m_trackers;
};
