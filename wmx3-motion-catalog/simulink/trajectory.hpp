#pragma once
#include <cmath>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

// Limits for this 0 -> 200 demonstration, not machine safety limits.
inline std::vector<double> read_trajectory(const std::filesystem::path& path) {
    std::ifstream file(path);
    std::string line;
    if (!std::getline(file, line) || (line != "ms,position" && line != "ms,position\r"))
        throw std::runtime_error("Expected points.csv with header ms,position");
    std::vector<double> points;
    double previous_step = 0;
    while (std::getline(file, line)) {
        std::istringstream row(line);
        int ms;
        char comma;
        double p;
        if (points.size() > 500 || !(row >> ms >> comma >> p) || comma != ',' ||
            ms != static_cast<int>(points.size()) || !std::isfinite(p) ||
            p < 0 || p > 200 || (ms == 0 && p != 0) || (row >> std::ws && !row.eof()))
            throw std::runtime_error("Invalid point at index " + std::to_string(points.size()));
        const double step = points.empty() ? 0 : p - points.back();
        if (step < 0 || step > 0.8 || std::abs(step - previous_step) > 0.006)
            throw std::runtime_error("Out-of-range step or step change at ms " + std::to_string(ms));
        previous_step = step;
        points.push_back(p);
    }
    if (file.bad() || points.size() != 501 || points.back() != 200 || previous_step > 0.006)
        throw std::runtime_error("Expected 501 points ending at rest at 200");
    return points;
}
