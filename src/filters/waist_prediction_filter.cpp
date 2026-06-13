#include "waist_prediction_filter.hpp"

#include <cmath>
#include <optional>
#include <string_view>

namespace filters {
namespace {

constexpr std::string_view kWaistName = "waist";
constexpr std::string_view kChestName = "chest";
constexpr std::string_view kLeftKneeName = "left_knee";
constexpr std::string_view kRightKneeName = "right_knee";

constexpr double kChestWeight = 0.5;
constexpr double kLegWeight = 0.25;

double Dot(const pose_converter::Quaternion &a, const pose_converter::Quaternion &b) {
    return a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z;
}

pose_converter::Quaternion AlignedTo(const pose_converter::Quaternion &q,
                                     const pose_converter::Quaternion &reference) {
    if (Dot(q, reference) >= 0.0) {
        return q;
    }

    return {-q.w, -q.x, -q.y, -q.z};
}

pose_converter::Quaternion Normalize(const pose_converter::Quaternion &q) {
    const double length = std::sqrt(Dot(q, q));
    if (length == 0.0) {
        return {};
    }

    return {q.w / length, q.x / length, q.y / length, q.z / length};
}

pose_converter::Quaternion WeightedAverage(const pose_converter::Quaternion &chest,
                                           const pose_converter::Quaternion &leftKnee,
                                           const pose_converter::Quaternion &rightKnee) {
    const pose_converter::Quaternion left = AlignedTo(leftKnee, chest);
    const pose_converter::Quaternion right = AlignedTo(rightKnee, chest);

    return Normalize({
        chest.w * kChestWeight + left.w * kLegWeight + right.w * kLegWeight,
        chest.x * kChestWeight + left.x * kLegWeight + right.x * kLegWeight,
        chest.y * kChestWeight + left.y * kLegWeight + right.y * kLegWeight,
        chest.z * kChestWeight + left.z * kLegWeight + right.z * kLegWeight,
    });
}

} // namespace

void WaistPredictionFilter::Apply(pose_converter::Skeleton &skeleton) {
    const std::optional<pose_converter::TrackerIndex> waistIndex =
        pose_converter::FindTrackerIndexByName(skeleton, kWaistName);
    const std::optional<pose_converter::TrackerIndex> chestIndex =
        pose_converter::FindTrackerIndexByName(skeleton, kChestName);
    const std::optional<pose_converter::TrackerIndex> leftKneeIndex =
        pose_converter::FindTrackerIndexByName(skeleton, kLeftKneeName);
    const std::optional<pose_converter::TrackerIndex> rightKneeIndex =
        pose_converter::FindTrackerIndexByName(skeleton, kRightKneeName);

    if (!waistIndex || !chestIndex || !leftKneeIndex || !rightKneeIndex) {
        return;
    }

    pose_converter::Bone &waist = skeleton[*waistIndex];
    waist.joint.tilt = WeightedAverage(
        skeleton[*chestIndex].joint.tilt,
        skeleton[*leftKneeIndex].joint.tilt,
        skeleton[*rightKneeIndex].joint.tilt);
}

} // namespace filters
