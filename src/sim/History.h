#pragma once

#include <array>
#include <cstddef>
#include <vector>

// One graph line per channel. Angles are stored in degrees.
enum class Channel
{
    Time, X, EstX, TargetX, Y, EstY, TargetY, Z, EstZ, TargetZ,
    Roll, EstRoll, Pitch, EstPitch, Yaw, EstYaw, Count
};

constexpr std::size_t kChannels = static_cast<std::size_t>(Channel::Count);
using HistorySample = std::array<double, kChannels>;

// Keeps the newest kMax samples (30 s at 20 Hz).
class History
{
public:
    static constexpr std::size_t kMax = 600;

    void Add(const HistorySample& sample)
    {
        for (std::size_t i = 0; i < kChannels; ++i)
        {
            if (m_data[i].size() == kMax) m_data[i].erase(m_data[i].begin());
            m_data[i].push_back(sample[i]);
        }
    }

    void Clear() { for (auto& channel : m_data) channel.clear(); }

    const std::vector<double>& Get(Channel c) const { return m_data[static_cast<std::size_t>(c)]; }
    std::size_t Size() const { return m_data[0].size(); }

private:
    std::array<std::vector<double>, kChannels> m_data;
};