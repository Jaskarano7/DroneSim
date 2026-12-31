#include <algorithm>
#include <cstdio>
#include <fstream>
#include <string>
#include <vector>

#include "sim/FlightLogger.h"

static int failures = 0;
#define CHECK(c) do { if (!(c)) { std::printf("FAIL line %d: %s\n", __LINE__, #c); ++failures; } } while (0)

static std::vector<std::string> ReadLines(const char* path)
{
    std::ifstream in(path);
    std::vector<std::string> lines;
    for (std::string line; std::getline(in, line);) lines.push_back(line);
    return lines;
}

static long long Commas(const std::string& s) { return std::count(s.begin(), s.end(), ','); }

int main()
{
    const char* path = "logger_test.csv";
    sim::FlightLogger log(5);
    sim::LogSample s;
    s.truth.x = 1.5;

    CHECK(!log.Active());
    log.Log(s, 0.002);                       // not started: ignored

    CHECK(log.Start(path));
    for (int i = 0; i < 11; ++i) log.Log(s, 0.002);   // rows at steps 0, 5, 10
    log.Stop();
    log.Log(s, 0.002);                       // stopped: ignored

    auto lines = ReadLines(path);
    CHECK(lines.size() == 4);
    if (lines.size() == 4)
    {
        CHECK(lines[0].rfind("t,true_x", 0) == 0);
        CHECK(lines[1].rfind("0,1.5,", 0) == 0);
        CHECK(lines[2].rfind("0.01,", 0) == 0);
        CHECK(Commas(lines[0]) == Commas(lines[1]));
    }

    CHECK(log.Start(path));                  // time starts again at 0
    log.Log(s, 0.002);
    log.Stop();
    lines = ReadLines(path);
    CHECK(lines.size() == 2);
    if (lines.size() == 2) CHECK(lines[1].rfind("0,", 0) == 0);

    std::remove(path);
    if (failures == 0) std::printf("All LoggerTests passed\n");
    return failures == 0 ? 0 : 1;
}