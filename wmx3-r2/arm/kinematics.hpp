// Forward and inverse kinematics of the Dobot CR3A. The same calculation as kinematics.py.
#pragma once
#include <Eigen/Dense>

#include <array>
#include <cmath>
#include <stdexcept>

struct Flange {
    Eigen::Vector3d position = Eigen::Vector3d::Zero();
    Eigen::Matrix3d orientation = Eigen::Matrix3d::Identity();  // The tool points along the third column.
    Eigen::Matrix<double, 6, 6> jacobian;
};

inline Flange flange(const std::array<double, 6>& angles) {
    // Origin of each joint in the frame of the previous one: xyz [m] and rpy [rad].
    // From dobot_cr3a.xacro in https://github.com/movensys/movensys-manipulator (MIT License).
    static constexpr double origins[6][6] = {
        {0, 0, 0.1283, 0, 0, 0},       {0, 0, 0, 1.5708, 1.5708, 0},   {-0.274, 0, 0, 0, 0, 0},
        {-0.23, 0, 0.1283, 0, 0, -1.5708}, {0, -0.116, 0, 1.5708, 0, 0}, {0, 0.105, 0, -1.5708, 0, 0}};
    static const auto turns = [] {
        std::array<Eigen::Matrix3d, 6> result;
        for (int j = 0; j < 6; ++j)
            result[j] = (Eigen::AngleAxisd(origins[j][5], Eigen::Vector3d::UnitZ()) * Eigen::AngleAxisd(origins[j][4], Eigen::Vector3d::UnitY()) *
                         Eigen::AngleAxisd(origins[j][3], Eigen::Vector3d::UnitX())).toRotationMatrix();
        return result;
    }();
    Flange f;
    std::array<Eigen::Vector3d, 6> places, axes;
    for (int j = 0; j < 6; ++j) {
        f.position += f.orientation * Eigen::Vector3d(origins[j][0], origins[j][1], origins[j][2]);
        f.orientation = f.orientation * turns[j];
        places[j] = f.position;
        axes[j] = f.orientation.col(2);
        f.orientation = f.orientation * Eigen::AngleAxisd(angles[j], Eigen::Vector3d::UnitZ()).toRotationMatrix();
    }
    for (int j = 0; j < 6; ++j) f.jacobian.col(j) << axes[j].cross(f.position - places[j]), axes[j];
    return f;
}

// Joint angles that move the flange by this distance [m] along the tool, with the same orientation. seed is where the search starts.
inline std::array<double, 6> along_tool(const std::array<double, 6>& angles, double distance, std::array<double, 6> seed) {
    const Flange from = flange(angles);
    const Eigen::Vector3d target = from.position + distance * from.orientation.col(2);
    for (int i = 0; i < 20; ++i) {
        const Flange f = flange(seed);
        Eigen::Matrix<double, 6, 1> error;
        Eigen::Vector3d turn = Eigen::Vector3d::Zero();
        for (int k = 0; k < 3; ++k) turn += f.orientation.col(k).cross(from.orientation.col(k)) / 2;
        error << target - f.position, turn;
        if (error.cwiseAbs().maxCoeff() < 1e-10) return seed;
        const Eigen::Matrix<double, 6, 1> step = f.jacobian.partialPivLu().solve(error);
        for (int j = 0; j < 6; ++j) seed[j] += step[j];
    }
    throw std::runtime_error("No joint angles for the corrected position");
}
