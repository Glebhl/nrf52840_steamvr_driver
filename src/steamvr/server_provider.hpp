#pragma once

#include <openvr_driver.h>

#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string_view>
#include <unordered_map>
#include <vector>

#include "../filters/double_click_filter.hpp"
#include "../filters/full_reset_filter.hpp"
#include "../filters/mount_offset_filter.hpp"
#include "../filters/waist_prediction_filter.hpp"
#include "../filters/yaw_correction_filter.hpp"
#include "../serial/serial_packet.hpp"
#include "../serial/serial_reader.hpp"
#include "pose_converter.hpp"
#include "tracker_device.hpp"

// Owns all trackers
class ServerProvider : public vr::IServerTrackedDeviceProvider {
  public:
    ServerProvider();

    // IServerTrackedDeviceProvider interface
    vr::EVRInitError Init(vr::IVRDriverContext *pDriverContext) override;
    void Cleanup() override;
    const char *const *GetInterfaceVersions() override;
    void RunFrame() override;
    bool ShouldBlockStandbyMode() override;
    void EnterStandby() override;
    void LeaveStandby() override;

    // Per-tracker updates
    bool UpdateTrackerPose(std::string_view name, const vr::DriverPose_t &pose);
    bool SetTrackerTrackingActive(std::string_view name, bool isActive);
    bool UpdateTrackerBatteryCharge(std::string_view name, float charge);
    bool ApplySkeletonPose(const pose_converter::Skeleton &skeleton, const pose_converter::Vector3 &headPosition);

    // Captures a yaw offset for every tracker that has data so they all face the
    // HMD's current heading. The offset is applied before the mounting offsets.
    // Not wired to any trigger yet — call this to perform a reset.
    void ResetYaw();

    // Captures a full-orientation reset for every tracker that has data. The
    // reset is applied after yaw correction and mounting offsets.
    void FullReset();

  private:
    enum class PendingDoubleClickAction {
        None,
        ResetYaw,
        FullReset,
    };

    TrackerDevice *FindTracker(std::string_view name);
    TrackerDevice *TrackerAt(pose_converter::TrackerIndex index);

    // Called by the serial reader thread for every decoded radio packet.
    void OnSerialPacket(const serial::RadioPacket &packet);
    void HandleTrackerDoubleClick(pose_converter::TrackerIndex trackerIndex,
                                  std::string_view trackerName);
    void ApplyPendingTrackerDoubleClick(PendingDoubleClickAction expectedAction);

    // Copies the latest raw tracker orientations into the skeleton's bone tilts.
    // The filter pipeline in RunFrame then refines them in place.
    void UpdateSkeletonFromInputs();
    void CreateSkeleton();
    void CreateTrackerAssignments();

    // Latest raw sensor values reported for a tracker over serial.
    struct TrackerInput {
        pose_converter::Quaternion orientation;
        pose_converter::Vector3 linearAcceleration;
        pose_converter::Vector3 angularVelocity;
    };

    std::vector<std::unique_ptr<TrackerDevice>> m_trackers;
    pose_converter::Skeleton m_skeleton;
    pose_converter::ConversionWorkspace m_conversionWorkspace;
    pose_converter::TrackerPoseList m_trackerPoses;

    // Skeleton processing pipeline, applied in order each frame.
    filters::DoubleClickFilter m_doubleClickFilter;
    filters::YawCorrectionFilter m_yawCorrectionFilter;
    filters::MountOffsetFilter m_mountOffsetFilter;
    filters::FullResetFilter m_fullResetFilter;
    filters::WaistPredictionFilter m_waistPredictionFilter;

    std::unique_ptr<serial::SerialReader> m_serialReader;
    std::mutex m_inputMutex;
    std::vector<TrackerInput> m_trackerInputs;
    std::unordered_map<uint32_t, pose_converter::TrackerIndex> m_trackerAssignments;

    PendingDoubleClickAction m_pendingDoubleClickAction = PendingDoubleClickAction::None;
    std::chrono::steady_clock::time_point m_pendingDoubleClickAt = {};
};
