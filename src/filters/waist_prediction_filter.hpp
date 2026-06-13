#pragma once

#include "../steamvr/pose_converter.hpp"
#include "skeleton_filter.hpp"

namespace filters {

// Predicts the waist bone from nearby tracked bones. The skeleton stores bone
// tilts, not explicit positions; the pose converter resolves the waist position
// from this estimated tilt and the configured chest -> waist length.
class WaistPredictionFilter : public ISkeletonFilter {
  public:
    void Apply(pose_converter::Skeleton &skeleton) override;
};

} // namespace filters
