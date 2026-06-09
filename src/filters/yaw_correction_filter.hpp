#pragma once

#include <mutex>
#include <string_view>
#include <unordered_map>

#include "../steamvr/pose_converter.hpp"
#include "skeleton_filter.hpp"

namespace filters {

// Rotates each tracker about the world up axis so its heading matches a captured
// reference (the HMD's). This is a pure world-frame yaw, so it runs before the
// mount offset — otherwise a mount's own yaw could compensate it away.
//
// The filter is a pass-through until CaptureReference records a correction for a
// tracker. CaptureReference may be called from a different thread than Apply
// (e.g. a reset trigger vs. the driver's frame loop), so the correction table is
// guarded by a mutex.
class YawCorrectionFilter : public ISkeletonFilter {
  public:
    void Apply(pose_converter::Skeleton &skeleton) override;

    // Records a correction so that, after Apply, a tracker currently reporting
    // the raw `orientation` faces `referenceYaw` (radians about world up).
    // Re-recording overrides any previous correction for that tracker.
    void CaptureReference(std::string_view trackerName,
                          const pose_converter::Quaternion &orientation,
                          double referenceYaw);

  private:
    std::mutex m_mutex;
    std::unordered_map<std::string_view, pose_converter::Quaternion> m_corrections;
};

} // namespace filters
