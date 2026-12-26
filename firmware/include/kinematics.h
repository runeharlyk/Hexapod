#ifndef Kinematics_h
#define Kinematics_h

#include <leg_design.h>
#include <utils/math_utils.h>
#include <message_types.h>

namespace legs_in_use {
constexpr HexapodConfig hexapodConfig = {{44.82, 61.03, 44.82, -44.82, -61.03, -44.82},
                                         {74.82, 0, -74.82, 74.82, 0, -74.82},
                                         {45, 0, -45, -225, -180, -135},
                                         0,
                                         38,
                                         54.06,
                                         97};
} // namespace legs_in_use
inline constexpr const HexapodConfig &hexapodConfig = NEW_LEGS ? new_legs::CONFIG : legs_in_use::hexapodConfig;

constexpr void get_transformation_matrix(const BodyStateMsg &b, float T[4][4]) {
    float co = cosf(b.omega), so = sinf(b.omega);
    float cp = cosf(b.phi), sp = sinf(b.phi);
    float cs = cosf(b.psi), ss = sinf(b.psi);

    T[0][0] = cp * cs;
    T[0][1] = -cp * ss;
    T[0][2] = sp;
    T[0][3] = b.xm;
    T[1][0] = so * sp * cs + ss * co;
    T[1][1] = -so * sp * ss + co * cs;
    T[1][2] = -so * cp;
    T[1][3] = b.ym;
    T[2][0] = so * ss - sp * co * cs;
    T[2][1] = so * cs + sp * ss * co;
    T[2][2] = co * cp;
    T[2][3] = b.zm;
    T[3][0] = 0;
    T[3][1] = 0;
    T[3][2] = 0;
    T[3][3] = 1;
}

// The legs in use: each leg's joint travel in degrees, in leg order, coxa, femur and tibia each, as everything without
// a servo calibration takes it: the walkable envelope and the stand's feasibility (gait_speed.h), the animation
// player's clamp, the servos (ServoController, within each coxa's calibrated safe pulses as well), and the copies in
// simulation/src/robot/animation.py, COXA/FEMUR/TIBIA_RANGE in simulation/src/resources/build_model.py, the app's joint
// drag (app/src/lib/joint-drive.ts) and its model.xacro, each kept equal by a test.
// A coxa is bounded by its servo's travel and by the legs meeting each other (leg_clearance.h), nothing else, except a
// middle coxa, whose servo connections meet the body:
// - a corner coxa (legs 0, 2, 3, 5) turns +-90 deg, the servo's travel; turning freely, the right front coxa met the
//   middle leg at 160 counts and the body near the servo's own end at 526 (bench, 2026-11-01);
// - a middle coxa (legs 1, 4) turns +-45 deg: leg 1's met the body at -48 and +66.5 deg (195 and 424 counts about its
//   centre of 291, bench, 2026-11-01), and 45 is the short side less 3 deg; leg 4's has the same range (bench,
//   2026-11-03).
static constexpr float JOINT_LIMIT_DEG[6][3] = {{90.0f, 90.0f, 149.0f}, {45.0f, 90.0f, 149.0f}, {90.0f, 90.0f, 149.0f},
                                                {90.0f, 90.0f, 149.0f}, {45.0f, 90.0f, 149.0f}, {90.0f, 90.0f, 149.0f}};

// What every check and clamp takes: the travel of a leg's coxa, femur or tibia, 0 to 2.
constexpr JointTravel jointTravel(int leg, int joint) {
    if constexpr (NEW_LEGS)
        return joint == 0 ? new_legs::COXA_TRAVEL[leg] : joint == 1 ? new_legs::FEMUR_TRAVEL : new_legs::TIBIA_TRAVEL;
    return {-JOINT_LIMIT_DEG[leg][joint], JOINT_LIMIT_DEG[leg][joint]};
}

// A tibia's travel with its leg's femur at `femur`, and a femur's with its tibia at `tibia`: the new legs' knees fold
// less the lower the femur (leg_design.h).
constexpr JointTravel tibiaTravel(int leg, float femur) {
    JointTravel travel = jointTravel(leg, 2);
    if constexpr (NEW_LEGS) travel.min = std::max(travel.min, -new_legs::foldLimit(femur));
    return travel;
}
constexpr JointTravel femurTravel(int leg, float tibia) {
    JointTravel travel = jointTravel(leg, 1);
    if constexpr (NEW_LEGS) travel.min = std::max(travel.min, new_legs::lowestFemur(-tibia));
    return travel;
}

// A coxa's travel with its leg's tibia at `tibia`: the new legs' turn less towards the leg beside them the straighter
// the knee.
constexpr JointTravel coxaTravelOver(int leg, float tibia) {
    JointTravel travel = jointTravel(leg, 0);
    if constexpr (NEW_LEGS) {
        const float most = new_legs::towardsNeighbour(-tibia);
        if (travel.min == -new_legs::NEIGHBOUR_DEG) travel.min = -most;
        if (travel.max == new_legs::NEIGHBOUR_DEG) travel.max = most;
    }
    return travel;
}
// The straightest a tibia stands under its leg's coxa at `coxa`.
constexpr float straightestTibia(int leg, float coxa) {
    const JointTravel travel = jointTravel(leg, 2);
    if constexpr (NEW_LEGS) {
        const float side = coxa < 0 ? -jointTravel(leg, 0).min : jointTravel(leg, 0).max;
        if (side == new_legs::NEIGHBOUR_DEG) return std::min(travel.max, -new_legs::leastFold(coxa < 0 ? -coxa : coxa));
    }
    return travel.max;
}

// By joint angle in servo order.
constexpr JointTravel jointTravel(int angle) { return jointTravel(angle / 3, angle % 3); }

// Angle `angle`'s travel in the whole pose `angles`, 18 in servo order.
constexpr JointTravel travelInPose(const float *angles, int angle) {
    const int leg = angle / 3, joint = angle % 3;
    if (joint == 0) return coxaTravelOver(leg, angles[angle + 2]);
    return joint == 2 ? tibiaTravel(leg, angles[angle - 1]) : jointTravel(angle);
}

// The coxa travel TUNED was searched and WALK_NN's policy trained within, which the servos keep for them until they are
// searched or trained again: without it TUNED drives legs 1 and 2 into each other (simulation/leg_clearance.py). The
// research and TUNED-search tools read the coxa's travel from the MuJoCo model, which is each leg's JOINT_LIMIT_DEG, so
// a search run again yields a gait this still clips at 31.5 deg until TUNED's limit is revisited.
static constexpr float TRAINED_COXA_LIMIT_DEG = 31.5f;

class Kinematics {
  private:
    float mountX[6], mountY[6], rootJ1, j1J2, j2J3, j3Tip;
    float ca[6], sa[6], mountPos[6][3];

  public:
    Kinematics(const HexapodConfig &c = hexapodConfig) {
        rootJ1 = c.rootToJoint1;
        j1J2 = c.joint1ToJoint2;
        j2J3 = c.joint2ToJoint3;
        j3Tip = c.joint3ToTip;
        for (int i = 0; i < 6; i++) {
            mountX[i] = c.mountX[i];
            mountY[i] = c.mountY[i];
            float a = c.mountAngle[i] * M_PI / 180;
            ca[i] = std::cos(a);
            sa[i] = std::sin(a);
            mountPos[i][0] = mountX[i];
            mountPos[i][1] = mountY[i];
            mountPos[i][2] = 0;
        }
    }

    void inverseKinematics(const BodyStateMsg &b, float ang[18]) {
        float T[4][4], w[4], dx, dy, radial, vertical, base, lr2, lr, c1, c2;

        get_transformation_matrix(b, T);

        for (int i = 0; i < 6; i++) {
            MAT_MULT(T, b.feet[i], w, 4, 4, 1);

            float wx = w[0] - mountPos[i][0];
            float wy = w[1] - mountPos[i][1];
            float wz = w[2] - mountPos[i][2];

            float lx = wx * ca[i] + wy * sa[i];
            float ly = wx * sa[i] - wy * ca[i];
            float lz = wz;

            dx = lx - rootJ1;
            dy = ly;
            float a0 = -atan2f(dy, dx);

            radial = hypotf(dx, dy) - j1J2;
            vertical = lz;
            base = atan2f(vertical, radial);
            lr2 = radial * radial + vertical * vertical;
            lr = sqrtf(lr2);

            c1 = (lr2 + j2J3 * j2J3 - j3Tip * j3Tip) / (2 * j2J3 * lr);
            c2 = (lr2 - j2J3 * j2J3 + j3Tip * j3Tip) / (2 * j3Tip * lr);
            c1 = fmaxf(-1, fminf(1, c1));
            c2 = fmaxf(-1, fminf(1, c2));

            float a1 = acosf(c1);
            float a2 = acosf(c2);

            ang[i * 3 + 0] = RAD_TO_DEG_F(a0);
            ang[i * 3 + 1] = RAD_TO_DEG_F(base + a1);
            ang[i * 3 + 2] = RAD_TO_DEG_F(-(a1 + a2));
        }
    }

    // True when foot i of b lies inside the leg's reach annulus, which is equivalent up to rounding to
    // the condition under which neither acos argument in inverseKinematics saturates. Mirrors foot_reachable() in
    // simulation/src/robot/animation.py.
    bool footReachable(const BodyStateMsg &b, int i) const {
        float T[4][4], w[4];
        get_transformation_matrix(b, T);
        MAT_MULT(T, b.feet[i], w, 4, 4, 1);
        const float wx = w[0] - mountPos[i][0];
        const float wy = w[1] - mountPos[i][1];
        const float lx = wx * ca[i] + wy * sa[i];
        const float ly = wx * sa[i] - wy * ca[i];
        const float dx = lx - rootJ1;
        const float radial = hypotf(dx, ly) - j1J2;
        const float lr = hypotf(radial, w[2] - mountPos[i][2]);
        return fabsf(j2J3 - j3Tip) <= lr && lr <= j2J3 + j3Tip;
    }
};

#endif