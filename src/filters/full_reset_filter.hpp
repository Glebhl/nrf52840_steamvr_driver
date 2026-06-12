#pragma once

#include <mutex>
#include <vector>

#include "../steamvr/pose_converter.hpp"
#include "skeleton_filter.hpp"

namespace filters {

// Applies a captured full-orientation correction per tracker. Until a tracker
// has a captured reset, its bone tilt passes through unchanged.
class FullResetFilter : public ISkeletonFilter {
  public:
    void Apply(pose_converter::Skeleton &skeleton) override;

    // Records a correction so that, after Apply, a tracker currently reporting
    // `orientation` becomes `referenceOrientation`.
    void CaptureReference(pose_converter::TrackerIndex trackerIndex,
                          const pose_converter::Quaternion &orientation,
                          const pose_converter::Quaternion &referenceOrientation);

  private:
    std::mutex m_mutex;
    std::vector<pose_converter::Quaternion> m_corrections;
};

} // namespace filters
