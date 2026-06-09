#pragma once

#include <string_view>

#include "../steamvr/pose_converter.hpp"
#include "skeleton_filter.hpp"

namespace filters {

// Removes the fixed rotation between a tracker's casing and the bone it is
// strapped to, so the resulting bone tilt reflects the limb rather than how the
// tracker happens to be mounted. The per-tracker mounting rotations are fixed
// configuration owned entirely by this filter (see mount_offset_filter.cpp).
class MountOffsetFilter : public ISkeletonFilter {
  public:
    void Apply(pose_converter::Skeleton &skeleton) override;

  private:
    // Mounting rotation for a tracker, or identity when it has no configured
    // mount (the bone tilt then passes through unchanged).
    static pose_converter::Quaternion MountRotationFor(std::string_view trackerName);
};

} // namespace filters
