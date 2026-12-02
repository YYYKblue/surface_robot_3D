#pragma once

#include <algorithm>
#include <filesystem>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace localization_maps
{
inline bool has_map_files(const std::filesystem::path &directory)
{
    namespace fs = std::filesystem;
    for (const auto *file : {"globalmap.pcd", "trajectory.pcd"})
        if (!fs::is_regular_file(directory / file) || fs::file_size(directory / file) == 0)
            return false;
    return true;
}

inline std::string select_map(const std::string &root, const std::string &name)
{
    namespace fs = std::filesystem;
    const auto parent = fs::absolute(root);
    if (!name.empty())
    {
        // '.' explicitly selects a legacy map stored directly in the root.
        if (name == ".." || name.find('/') != std::string::npos || name.find('\\') != std::string::npos)
            throw std::runtime_error("map_name must be a single directory name; use map_path for a full path.");
        const auto directory = name == "." ? parent : parent / name;
        if (!has_map_files(directory))
            throw std::runtime_error("Map requires nonempty globalmap.pcd and trajectory.pcd: " + directory.string());
        return directory.string();
    }

    std::vector<std::string> candidates;
    if (has_map_files(parent))
        candidates.push_back(".");
    if (fs::is_directory(parent))
        for (const auto &entry : fs::directory_iterator(parent))
            if (entry.is_directory() && has_map_files(entry.path()))
                candidates.push_back(entry.path().filename().string());

    if (candidates.size() == 1)
        return (candidates.front() == "." ? parent : parent / candidates.front()).string();

    std::sort(candidates.begin(), candidates.end());
    std::ostringstream message;
    message << (candidates.empty() ? "No saved map found in " : "Multiple maps found in ") << parent
            << ". Select a map with map_name:=<directory_name> (or set map_path to a map directory).";
    for (const auto &candidate : candidates)
        message << "\n  map_name:=" << candidate;
    throw std::runtime_error(message.str());
}

// The voxel cache generator is launched through a shell; keep paths one argument.
inline std::string shell_quote(const std::string &value)
{
    std::string quoted = "'";
    for (const auto character : value)
        quoted += character == '\'' ? "'\\''" : std::string(1, character);
    return quoted + "'";
}
} // namespace localization_maps
