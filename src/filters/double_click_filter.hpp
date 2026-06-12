#pragma once

#include <chrono>
#include <functional>
#include <string_view>
#include <vector>

#include "../steamvr/pose_converter.hpp"
#include "skeleton_filter.hpp"

namespace filters {

// Detects a double tap on a physical tracker from short acceleration spikes.
// Actions are intentionally not baked in: attach them with SetDoubleClickHandler.
class DoubleClickFilter : public ISkeletonFilter {
  public:
    using DoubleClickHandler = std::function<void(pose_converter::TrackerIndex trackerIndex,
                                                  std::string_view trackerName)>;

    void Apply(pose_converter::Skeleton &skeleton) override;
    void SetDoubleClickHandler(DoubleClickHandler handler);

  protected:
    virtual void OnDoubleClick(pose_converter::TrackerIndex trackerIndex,
                               std::string_view trackerName);

  private:
    struct TrackerState {
        bool aboveThreshold = false;
        std::chrono::steady_clock::time_point lastClick = {};
        std::chrono::steady_clock::time_point ignoreUntil = {};
    };

    void HandleClick(pose_converter::TrackerIndex trackerIndex, std::string_view trackerName,
                     std::chrono::steady_clock::time_point now);

    DoubleClickHandler m_handler;
    std::vector<TrackerState> m_trackerStates;
};

} // namespace filters
