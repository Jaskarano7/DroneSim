#pragma once

#include <filesystem>
#include <string>
#include <system_error>

namespace sim
{
    // Creates the folder if needed and returns "<folder>/flight_<stamp>.csv".
    inline std::string MakeLogPath(const std::string& folder, long long stamp)
    {
        std::error_code ignored;   // if this fails, opening the file fails too
        std::filesystem::create_directories(folder, ignored);
        const std::string name = "flight_" + std::to_string(stamp) + ".csv";
        return (std::filesystem::path(folder) / name).string();
    }
}