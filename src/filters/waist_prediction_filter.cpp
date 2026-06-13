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

constexpr double kChestWeight = 0.7;
constexpr double kLegWeight = 0.15;

pose_converter::Vector3 Add(const pose_converter::Vector3 &a, const pose_converter::Vector3 &b) {
    return {a.x + b.x, a.y + b.y, a.z + b.z};
}

pose_converter::Vector3 Scale(const pose_converter::Vector3 &v, double scale) {
    return {v.x * scale, v.y * scale, v.z * scale};
}

double Dot(const pose_converter::Vector3 &a, const pose_converter::Vector3 &b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

pose_converter::Vector3 Cross(const pose_converter::Vector3 &a, const pose_converter::Vector3 &b) {
    return {
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x,
    };
}

pose_converter::Vector3 Normalize(const pose_converter::Vector3 &v) {
    const double length = std::sqrt(Dot(v, v));
    if (length == 0.0) {
        return {};
    }

    return {v.x / length, v.y / length, v.z / length};
}

double Dot(const pose_converter::Quaternion &a, const pose_converter::Quaternion &b) {
    return a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z;
}

pose_converter::Quaternion Normalize(const pose_converter::Quaternion &q) {
    const double length = std::sqrt(Dot(q, q));
    if (length == 0.0) {
        return {};
    }

    return {q.w / length, q.x / length, q.y / length, q.z / length};
}

pose_converter::Vector3 Rotate(const pose_converter::Quaternion &q, const pose_converter::Vector3 &v) {
    const double tx = 2.0 * (q.y * v.z - q.z * v.y);
    const double ty = 2.0 * (q.z * v.x - q.x * v.z);
    const double tz = 2.0 * (q.x * v.y - q.y * v.x);

    return {
        v.x + q.w * tx + (q.y * tz - q.z * ty),
        v.y + q.w * ty + (q.z * tx - q.x * tz),
        v.z + q.w * tz + (q.x * ty - q.y * tx),
    };
}

pose_converter::Quaternion RotationBetween(pose_converter::Vector3 from, pose_converter::Vector3 to) {
    from = Normalize(from);
    to = Normalize(to);

    const pose_converter::Vector3 axis = Cross(from, to);
    const double w = 1.0 + Dot(from, to);
    return Normalize({w, axis.x, axis.y, axis.z});
}

pose_converter::Quaternion PredictWaistTilt(const pose_converter::Quaternion &chest,
                                            const pose_converter::Quaternion &leftKnee,
                                            const pose_converter::Quaternion &rightKnee) {
    constexpr pose_converter::Vector3 kLocalDown = {0.0, -1.0, 0.0};

    const pose_converter::Vector3 chestDown = Rotate(chest, kLocalDown);
    const pose_converter::Vector3 predictedDown = Normalize(Add(
        Scale(chestDown, kChestWeight),
        Add(
            Scale(Rotate(leftKnee, kLocalDown), kLegWeight),
            Scale(Rotate(rightKnee, kLocalDown), kLegWeight))));

    const pose_converter::Quaternion swing = RotationBetween(chestDown, predictedDown);
    return Normalize(pose_converter::Multiply(swing, chest));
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
    waist.joint.tilt = PredictWaistTilt(
        skeleton[*chestIndex].joint.tilt,
        skeleton[*leftKneeIndex].joint.tilt,
        skeleton[*rightKneeIndex].joint.tilt);
}

} // namespace filters
