#pragma once

#include <algorithm>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "math/Vec3.h"
#include "physics/Obstacles.h"

// Everything the user can edit in the world.
struct Scene
{
    std::vector<sim::Box> boxes;
    std::vector<sim::Vec3> waypoints;
};

inline Scene DefaultScene()
{
    Scene s;
    s.boxes = { { sim::Vec3{ 2.6, 1.2, 0.0 }, sim::Vec3{ 3.4, 1.8, 1.0 } },
                { sim::Vec3{ 1.25, 1.25, 0.0 }, sim::Vec3{ 1.75, 1.75, 2.5 } },
                { sim::Vec3{ 1.0, 4.2, 0.0 }, sim::Vec3{ 2.0, 4.6, 2.0 } } };
    s.waypoints = { { 3.0, 0.0, 1.5 }, { 3.0, 3.0, 2.0 }, { 0.0, 3.0, 1.5 }, { 0.0, 0.0, 1.0 } };
    return s;
}

// Keep sizes and positions sensible (also protects against a hand-edited file).
inline void SanitizeScene(Scene& s)
{
    if (s.boxes.size() > 50) s.boxes.resize(50);
    if (s.waypoints.size() > 50) s.waypoints.resize(50);

    for (sim::Box& b : s.boxes)
    {
        const double w = std::clamp(b.hi.x - b.lo.x, 0.4, 10.0);
        const double d = std::clamp(b.hi.y - b.lo.y, 0.4, 10.0);
        const double h = std::clamp(b.hi.z - b.lo.z, 0.4, 10.0);
        const double x = std::clamp((b.lo.x + b.hi.x) / 2.0, -20.0, 20.0);
        const double y = std::clamp((b.lo.y + b.hi.y) / 2.0, -20.0, 20.0);
        const double z = std::clamp(b.lo.z, 0.0, 10.0);
        b.lo = sim::Vec3{ x - w / 2.0, y - d / 2.0, z };
        b.hi = sim::Vec3{ x + w / 2.0, y + d / 2.0, z + h };
    }
    for (sim::Vec3& p : s.waypoints)
    {
        p.x = std::clamp(p.x, -20.0, 20.0);
        p.y = std::clamp(p.y, -20.0, 20.0);
        p.z = std::clamp(p.z, 0.3, 10.0);
    }
}

// Is a drone with its centre at p touching or inside a box?
inline bool InsideAnyBox(const Scene& s, const sim::Vec3& p, double margin)
{
    for (const sim::Box& b : s.boxes)
        if (p.x > b.lo.x - margin && p.x < b.hi.x + margin &&
            p.y > b.lo.y - margin && p.y < b.hi.y + margin &&
            p.z > b.lo.z - margin && p.z < b.hi.z + 0.04)
            return true;
    return false;
}

// Text format: "box lx ly lz hx hy hz" or "wp x y z", one per line.
inline bool SaveScene(const char* path, const Scene& s)
{
    std::ofstream out(path);
    if (!out) return false;
    out.precision(10);
    for (const sim::Box& b : s.boxes)
        out << "box " << b.lo.x << ' ' << b.lo.y << ' ' << b.lo.z << ' '
        << b.hi.x << ' ' << b.hi.y << ' ' << b.hi.z << '\n';
    for (const sim::Vec3& p : s.waypoints)
        out << "wp " << p.x << ' ' << p.y << ' ' << p.z << '\n';
    out.flush();
    return static_cast<bool>(out);
}

// False if there is no file. Bad lines are skipped.
inline bool LoadScene(const char* path, Scene& s)
{
    std::ifstream in(path);
    if (!in) return false;

    Scene loaded;
    std::string line;
    while (std::getline(in, line))
    {
        std::istringstream row(line);
        std::string type;
        row >> type;
        if (type == "box")
        {
            sim::Box b;
            if (row >> b.lo.x >> b.lo.y >> b.lo.z >> b.hi.x >> b.hi.y >> b.hi.z)
                loaded.boxes.push_back(b);
        }
        else if (type == "wp")
        {
            sim::Vec3 p{ 0.0, 0.0, 0.0 };
            if (row >> p.x >> p.y >> p.z) loaded.waypoints.push_back(p);
        }
    }
    SanitizeScene(loaded);
    s = loaded;
    return true;
}