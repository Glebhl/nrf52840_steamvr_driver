#pragma once

#include <json.hpp>
#include <string>
#include <string_view>

namespace config {

class JsonConfig {
public:
    explicit JsonConfig(std::string relativePath);

    bool Load();
    bool Save() const;

    template <typename T>
    T Get(std::string_view key, const T &defaultValue) const {
        const nlohmann::json *value = Find(key);
        if (!value) return defaultValue;
        try {
            return value->get<T>();
        } catch (const nlohmann::json::exception &) {
            return defaultValue;
        }
    }

    template <typename T>
    bool Set(std::string_view key, const T &value) {
        nlohmann::json *target = FindOrCreate(key);
        if (!target) return false;
        *target = value;
        return true;
    }

private:
    static std::vector<std::string> SplitKey(std::string_view key);

    const nlohmann::json *Find(std::string_view key) const;
    nlohmann::json      *FindOrCreate(std::string_view key);

    std::string    m_relativePath;
    nlohmann::json m_data = nlohmann::json::object();
};

} // namespace config