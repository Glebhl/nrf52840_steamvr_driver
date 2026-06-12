#pragma once

#include "../steamvr/pose_converter.hpp"
#include <json.hpp>
#include <optional>
#include <string>
#include <vector>

namespace config {

using json = nlohmann::json;

struct SerialConfig {
    std::string port;
    int baudRate;
};

inline void from_json(const json &j, SerialConfig &s) {
    s.port = j.at("port").get<std::string>();
    s.baudRate = j.at("baudRate").get<int>();
}

inline void to_json(json &j, const SerialConfig &s) {
    j = json{
        {"port", s.port},
        {"baudRate", s.baudRate},
    };
}

struct MountOffsetDeg {
    double pitch;
    double yaw;
    double roll;
};

inline void from_json(const json &j, MountOffsetDeg &m) {
    m.pitch = j.at("pitch").get<double>();
    m.yaw = j.at("yaw").get<double>();
    m.roll = j.at("roll").get<double>();
}

inline void to_json(json &j, const MountOffsetDeg &m) {
    j = json{
        {"pitch", m.pitch},
        {"yaw", m.yaw},
        {"roll", m.roll},
    };
}

struct TrackerConfig {
    std::string name;
    std::string devId;
    MountOffsetDeg mountOffsetDeg;
};

inline void from_json(const json &j, TrackerConfig &t) {
    t.name = j.at("name").get<std::string>();
    t.devId = j.at("devId").get<std::string>();
    t.mountOffsetDeg = j.at("mountOffsetDeg").get<MountOffsetDeg>();
}

inline void to_json(json &j, const TrackerConfig &t) {
    j = json{
        {"name", t.name},
        {"devId", t.devId},
        {"mountOffsetDeg", t.mountOffsetDeg},
    };
}

struct SkeletonPart {
    std::string trackerName;
    double length;
    pose_converter::Vector3 parentOffset;
    std::optional<std::string> parent;
};

inline void from_json(const json &j, SkeletonPart &s) {
    s.trackerName = j.at("trackerName").get<std::string>();
    s.length = j.at("length").get<double>();

    s.parentOffset = {};
    const auto parentOffset = j.find("parentOffset");
    if (parentOffset != j.end() && !parentOffset->is_null()) {
        s.parentOffset = {
            parentOffset->at("x").get<double>(),
            parentOffset->at("y").get<double>(),
            parentOffset->at("z").get<double>(),
        };
    }

    const auto parent = j.find("parent");
    if (parent != j.end() && !parent->is_null()) {
        s.parent = parent->get<std::string>();
    } else {
        s.parent = std::nullopt;
    }
}

inline void to_json(json &j, const SkeletonPart &s) {
    j = json{
        {"trackerName", s.trackerName},
        {"length", s.length},
    };

    if (s.parentOffset.x != 0.0 || s.parentOffset.y != 0.0 || s.parentOffset.z != 0.0) {
        j["parentOffset"] = {
            {"x", s.parentOffset.x},
            {"y", s.parentOffset.y},
            {"z", s.parentOffset.z},
        };
    }

    if (s.parent) {
        j["parent"] = *s.parent;
    } else {
        j["parent"] = nullptr;
    }
}

struct Config {
    SerialConfig serial;
    std::vector<TrackerConfig> trackers;
    std::vector<SkeletonPart> skeleton;
};

inline void from_json(const json &j, Config &c) {
    c.serial = j.at("serial").get<SerialConfig>();
    c.trackers = j.at("trackers").get<std::vector<TrackerConfig>>();
    c.skeleton = j.at("skeleton").get<std::vector<SkeletonPart>>();
}

inline void to_json(json &j, const Config &c) {
    j = json{
        {"serial", c.serial},
        {"trackers", c.trackers},
        {"skeleton", c.skeleton},
    };
}

void load(const std::string &path);
void save(const std::string &path);

Config &get();

} // namespace config
