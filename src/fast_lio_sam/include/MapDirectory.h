#pragma once

#include <chrono>
#include <ctime>
#include <filesystem>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <string>

namespace mapping_maps
{
// Reserve a new directory before the backend creates any keyframes.
// create_directory is atomic: even simultaneous starts cannot share a session.
inline std::string create_session(const std::string &root, const std::string &name)
{
    namespace fs = std::filesystem;
    if (!name.empty() && (name == "." || name == ".." ||
                         name.find('/') != std::string::npos ||
                         name.find('\\') != std::string::npos))
        throw std::runtime_error("map_name must be a single new directory name.");

    const auto parent = fs::absolute(root);
    fs::create_directories(parent);
    if (!name.empty())
    {
        const auto directory = parent / name;
        if (!fs::create_directory(directory))
            throw std::runtime_error("Map directory already exists; refusing to overwrite: " + directory.string());
        return directory.string();
    }

    for (;;)
    {
        const auto now = std::chrono::system_clock::now();
        const auto seconds = std::chrono::time_point_cast<std::chrono::seconds>(now);
        const auto micros = std::chrono::duration_cast<std::chrono::microseconds>(now - seconds).count();
        const std::time_t time = std::chrono::system_clock::to_time_t(seconds);
        std::tm local_time{};
        localtime_r(&time, &local_time);
        std::ostringstream timestamp;
        timestamp << "map_" << std::put_time(&local_time, "%Y%m%d_%H%M%S")
                  << '_' << std::setfill('0') << std::setw(6) << micros;
        const auto directory = parent / timestamp.str();
        if (fs::create_directory(directory))
            return directory.string();
    }
}
} // namespace mapping_maps
