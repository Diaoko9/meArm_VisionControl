#pragma once

#include <QString>

namespace mearm {

struct KinematicsParams {
    double L0 = 68.0;
    double L1 = 80.0;
    double L2 = 80.0;
    double L3 = 58.0;

    double homeBaseDeg = 90.0;
    double homeShoulderDeg = 90.0;
    double homeElbowDeg = 90.0;
    double homeGripperDeg = 90.0;

    double minBaseDeg = 0.0;
    double maxBaseDeg = 180.0;
    double minShoulderDeg = 45.0;
    double maxShoulderDeg = 120.0;
    double minElbowDeg = 25.0;
    double maxElbowDeg = 120.0;
    double minGripperDeg = 90.0;
    double maxGripperDeg = 180.0;

    bool invertShoulder = true;
};

struct TipPosition {
    double xMm = 0.0;
    double yMm = 138.0;
    double zMm = 148.0;
};

struct JointAngles {
    double baseDeg = 90.0;
    double shoulderDeg = 90.0;
    double elbowDeg = 90.0;
    double gripperDeg = 90.0;
};

struct IkResult {
    bool reachable = false;
    double baseDeg = 90.0;
    double shoulderDeg = 90.0;
    double elbowDeg = 90.0;
    QString message;
};

class MeArmKinematics {
public:
    explicit MeArmKinematics(KinematicsParams params = {});

    const KinematicsParams& params() const { return params_; }
    void setParams(const KinematicsParams& params) { params_ = params; }

    // Analytical forward kinematics matching src/mearm_control/mearm_control/kinematics_node.py
    TipPosition forward(double baseDeg, double shoulderDeg, double elbowDeg) const;

    // Analytical inverse kinematics with joint limit enforcement
    IkResult inverse(double xMm, double yMm, double zMm) const;

    JointAngles clampJoints(const JointAngles& joints) const;

    // Planar linkage coordinates (R, Z) in mm for 2D side-view visualization
    struct PlanarLinks {
        double r0 = 0.0, z0 = 0.0;      // Base pedestal top (shoulder pivot)
        double r1 = 0.0, z1 = 0.0;      // Elbow pivot
        double r2 = 0.0, z2 = 0.0;      // Wrist pivot
        double rTip = 0.0, zTip = 0.0;  // Gripper tip
    };
    PlanarLinks computePlanarLinks(double shoulderDeg, double elbowDeg) const;

private:
    KinematicsParams params_;
};

}  // namespace mearm
