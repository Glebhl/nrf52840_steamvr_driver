#include "double_click_filter.hpp"

#include <cmath>
#include <utility>

namespace filters {
namespace {

constexpr double kClickAccelerationThresholdG = 1.8;
constexpr double kReleaseAccelerationThresholdG = 1.1;
constexpr auto kDoubleClickWindow = std::chrono::milliseconds(650);
constexpr auto kClickCooldown = std::chrono::milliseconds(120);

double Length(const pose_converter::Vector3 &v) {
    return std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
}

} // namespace

void DoubleClickFilter::SetDoubleClickHandler(DoubleClickHandler handler) {
    m_handler = std::move(handler);
}

void DoubleClickFilter::Apply(pose_converter::Skeleton &skeleton) {
    if (m_trackerStates.size() < skeleton.size()) {
        m_trackerStates.resize(skeleton.size());
    }

    const auto now = std::chrono::steady_clock::now();
    for (const pose_converter::Bone &bone : skeleton) {
        if (bone.trackerIndex >= m_trackerStates.size()) {
            continue;
        }

        TrackerState &state = m_trackerStates[bone.trackerIndex];
        const double accelerationG = Length(bone.joint.linearAcceleration);
        if (accelerationG <= kReleaseAccelerationThresholdG) {
            state.aboveThreshold = false;
            continue;
        }

        if (now < state.ignoreUntil || state.aboveThreshold ||
            accelerationG < kClickAccelerationThresholdG) {
            continue;
        }

        state.aboveThreshold = true;
        state.ignoreUntil = now + kClickCooldown;
        HandleClick(bone.trackerIndex, bone.trackerName, now);
    }
}

void DoubleClickFilter::HandleClick(pose_converter::TrackerIndex trackerIndex, std::string_view trackerName,
                                    std::chrono::steady_clock::time_point now) {
    TrackerState &state = m_trackerStates[trackerIndex];
    if (state.lastClick.time_since_epoch().count() != 0 &&
        now - state.lastClick <= kDoubleClickWindow) {
        state.lastClick = {};
        OnDoubleClick(trackerIndex, trackerName);
        return;
    }

    state.lastClick = now;
}

void DoubleClickFilter::OnDoubleClick(pose_converter::TrackerIndex trackerIndex,
                                      std::string_view trackerName) {
    if (m_handler) {
        m_handler(trackerIndex, trackerName);
    }
}

} // namespace filters
