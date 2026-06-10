#include "json_config.hpp"

#include <fstream>
#include <stdexcept>

namespace config {
namespace {

Config g_config;

Config loadConfig(const std::string &path) {
    std::ifstream file(path);

    if (!file) {
        throw std::runtime_error("Cannot open config file: " + path);
    }

    const json configJson = json::parse(file);
    return configJson.get<Config>();
}

void saveConfig(const std::string &path, const Config &config) {
    std::ofstream file(path);

    if (!file) {
        throw std::runtime_error("Cannot open config file for writing: " + path);
    }

    const json configJson = config;
    file << configJson.dump(4);
}

} // namespace

void load(const std::string &path) {
    g_config = loadConfig(path);
}

void save(const std::string &path) {
    saveConfig(path, g_config);
}

Config &get() {
    return g_config;
}

} // namespace config
