#pragma once

#include "../steamvr/pose_converter.hpp"

namespace filters {

// One stage in the skeleton processing pipeline. The driver builds a skeleton
// from the raw tracker orientations, then runs it through a chain of filters in
// order: each filter mutates the bone tilts in place before the next one sees
// them (raw -> yaw corrected -> mount compensated -> ...). Keeping every
// transform behind this interface is what stops correction logic from leaking
// back into the driver code.
class ISkeletonFilter {
  public:
    virtual ~ISkeletonFilter() = default;

    virtual void Apply(pose_converter::Skeleton &skeleton) = 0;
};

} // namespace filters
