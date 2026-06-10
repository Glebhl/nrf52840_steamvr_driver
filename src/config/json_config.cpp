#include "json_config.hpp"

#include <filesystem>
#include <fstream>

namespace config {

// --- helpers -----------------------------------------------------------------

std::vector<std::string> JsonConfig::SplitKey(std::string_view key) {
    std::vector<std::string> parts;
    std::size_t start = 0;
    while (start < key.size()) {
        const std::size_t end = key.find('.', start);
        auto part = std::string(key.substr(start, end - start));
        if (part.empty()) return {}; // invalid key
        parts.push_back(std::move(part));
        if (end == std::string_view::npos) break;
        start = end + 1;
    }
    return parts;
}

// --- public ------------------------------------------------------------------

JsonConfig::JsonConfig(std::string relativePath)
    : m_relativePath(std::move(relativePath)) {}

bool JsonConfig::Load() {
    try {
        const std::filesystem::path path(m_relativePath);

        if (!std::filesystem::exists(path)) {
            m_data = nlohmann::json::object();
            return Save();
        }

        std::ifstream file(path);
        if (!file) {
            m_data = nlohmann::json::object();
            return false;
        }

        file >> m_data;
        if (!m_data.is_object()) {
            m_data = nlohmann::json::object();
            return false;
        }

        return true;
    } catch (const std::filesystem::filesystem_error &) {
    } catch (const nlohmann::json::exception &) {
    } catch (const std::ios_base::failure &) {}

    m_data = nlohmann::json::object();
    return false;
}

bool JsonConfig::Save() const {
    try {
        const std::filesystem::path path(m_relativePath);
        const auto parent = path.parent_path();
        if (!parent.empty())
            std::filesystem::create_directories(parent);

        std::ofstream file(path);
        if (!file) return false;

        file << m_data.dump(4) << '\n';
        return static_cast<bool>(file);
    } catch (const std::filesystem::filesystem_error &) {
    } catch (const std::ios_base::failure &) {}

    return false;
}

// --- private -----------------------------------------------------------------

const nlohmann::json *JsonConfig::Find(std::string_view key) const {
    if (key.empty()) return nullptr;

    const auto parts = SplitKey(key);
    if (parts.empty()) return nullptr;

    const nlohmann::json *node = &m_data;
    for (const auto &part : parts) {
        if (!node->is_object()) return nullptr;
        const auto it = node->find(part);
        if (it == node->end()) return nullptr;
        node = &(*it);
    }
    return node;
}

nlohmann::json *JsonConfig::FindOrCreate(std::string_view key) {
    if (key.empty()) return nullptr;

    const auto parts = SplitKey(key);
    if (parts.empty()) return nullptr;

    if (!m_data.is_object())
        m_data = nlohmann::json::object();

    nlohmann::json *node = &m_data;
    for (std::size_t i = 0; i < parts.size() - 1; ++i) {
        nlohmann::json &next = (*node)[parts[i]];
        if (!next.is_object())
            next = nlohmann::json::object();
        node = &next;
    }
    return &(*node)[parts.back()];
}

} // namespace config