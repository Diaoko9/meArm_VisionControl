#include "core/mearm_kinematics.h"

#include <algorithm>
#include <cmath>

namespace mearm {
namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kDegToRad = kPi / 180.0;
constexpr double kRadToDeg = 180.0 / kPi;
}  // namespace

MeArmKinematics::MeArmKinematics(KinematicsParams params) : params_(params) {}

TipPosition MeArmKinematics::forward(double baseDeg, double shoulderDeg, double elbowDeg) const {
    // Match kinematics_node.py: remove home trim if any? Note kinematics_node.py uses raw joint radians directly.
    const double thB = baseDeg * kDegToRad;
    const double rawS = shoulderDeg * kDegToRad;
    const double thS = params_.invertShoulder ? (kPi - rawS) : rawS;
    const double thE = elbowDeg * kDegToRad - (kPi * 0.5);

    const double r = params_.L1 * std::cos(thS) + params_.L2 * std::cos(thE) + params_.L3;
    TipPosition tip;
    tip.xMm = r * std::cos(thB);
    tip.yMm = r * std::sin(thB);
    tip.zMm = params_.L0 + params_.L1 * std::sin(thS) + params_.L2 * std::sin(thE);
    return tip;
}

IkResult MeArmKinematics::inverse(double xMm, double yMm, double zMm) const {
    IkResult res;

    double baseDeg = std::atan2(yMm, xMm) * kRadToDeg;
    const double rW = std::hypot(xMm, yMm) - params_.L3;
    const double zW = zMm - params_.L0;
    const double D = std::hypot(rW, zW);

    if (rW < 5.0 || D > (params_.L1 + params_.L2 - 1.0) || D < 20.0) {
        res.reachable = false;
        res.message = QStringLiteral("Out of reach (D=%1 mm, R_wrist=%2 mm, Max=%3 mm)")
                          .arg(D, 0, 'f', 1)
                          .arg(rW, 0, 'f', 1)
                          .arg(params_.L1 + params_.L2, 0, 'f', 0);
        return res;
    }

    const double alpha1 = std::atan2(zW, rW);
    const double cA2 = std::clamp(
        (params_.L1 * params_.L1 + D * D - params_.L2 * params_.L2) / (2.0 * params_.L1 * D),
        -1.0, 1.0);
    const double cB = std::clamp(
        (params_.L1 * params_.L1 + params_.L2 * params_.L2 - D * D) / (2.0 * params_.L1 * params_.L2),
        -1.0, 1.0);

    const double shldGeomRad = alpha1 + std::acos(cA2);
    const double shldGeomDeg = shldGeomRad * kRadToDeg;
    double shldDeg = params_.invertShoulder ? (180.0 - shldGeomDeg) : shldGeomDeg;
    double elbwDeg = (shldGeomRad - (kPi - std::acos(cB))) * kRadToDeg + 90.0;

    // Home trim matching kinematics_node.py
    baseDeg += (params_.homeBaseDeg - 90.0);
    shldDeg += (params_.homeShoulderDeg - 90.0);
    elbwDeg += (params_.homeElbowDeg - 90.0);

    res.baseDeg = baseDeg;
    res.shoulderDeg = shldDeg;
    res.elbowDeg = elbwDeg;

    if (baseDeg < params_.minBaseDeg || baseDeg > params_.maxBaseDeg) {
        res.reachable = false;
        res.message = QStringLiteral("Base=%1 deg outside [%2..%3]")
                          .arg(baseDeg, 0, 'f', 1)
                          .arg(params_.minBaseDeg, 0, 'f', 0)
                          .arg(params_.maxBaseDeg, 0, 'f', 0);
        return res;
    }
    if (shldDeg < params_.minShoulderDeg || shldDeg > params_.maxShoulderDeg ||
        elbwDeg < params_.minElbowDeg || elbwDeg > params_.maxElbowDeg) {
        res.reachable = false;
        res.message = QStringLiteral("Joint limit: Shld=%1 [%2..%3], Elbw=%4 [%5..%6]")
                          .arg(shldDeg, 0, 'f', 1)
                          .arg(params_.minShoulderDeg, 0, 'f', 0)
                          .arg(params_.maxShoulderDeg, 0, 'f', 0)
                          .arg(elbwDeg, 0, 'f', 1)
                          .arg(params_.minElbowDeg, 0, 'f', 0)
                          .arg(params_.maxElbowDeg, 0, 'f', 0);
        return res;
    }

    res.reachable = true;
    res.message = QStringLiteral("Reachable (B=%1 deg, S=%2 deg, E=%3 deg)")
                      .arg(baseDeg, 0, 'f', 1)
                      .arg(shldDeg, 0, 'f', 1)
                      .arg(elbwDeg, 0, 'f', 1);
    return res;
}

JointAngles MeArmKinematics::clampJoints(const JointAngles& joints) const {
    JointAngles out;
    out.baseDeg = std::clamp(joints.baseDeg, params_.minBaseDeg, params_.maxBaseDeg);
    out.shoulderDeg = std::clamp(joints.shoulderDeg, params_.minShoulderDeg, params_.maxShoulderDeg);
    out.elbowDeg = std::clamp(joints.elbowDeg, params_.minElbowDeg, params_.maxElbowDeg);
    out.gripperDeg = std::clamp(joints.gripperDeg, params_.minGripperDeg, params_.maxGripperDeg);
    return out;
}

MeArmKinematics::PlanarLinks MeArmKinematics::computePlanarLinks(
    double shoulderDeg, double elbowDeg) const {
    const double rawS = shoulderDeg * kDegToRad;
    const double thS = params_.invertShoulder ? (kPi - rawS) : rawS;
    const double thE = elbowDeg * kDegToRad - (kPi * 0.5);

    PlanarLinks links;
    links.r0 = 0.0;
    links.z0 = params_.L0;
    links.r1 = params_.L1 * std::cos(thS);
    links.z1 = params_.L0 + params_.L1 * std::sin(thS);
    links.r2 = links.r1 + params_.L2 * std::cos(thE);
    links.z2 = links.z1 + params_.L2 * std::sin(thE);
    links.rTip = links.r2 + params_.L3;
    links.zTip = links.z2;
    return links;
}

}  // namespace mearm
