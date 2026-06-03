#include "KinematicDecouple/ankle.h"

//////********************print******************************//////
 

//////********************print******************************//////
Ankle::Ankle() {}
void Ankle::printVector3d(const Eigen::Vector3d &vec)
{
    std::cout << "[" << vec[0] << ", " << vec[1] << ", " << vec[2] << "]";
}

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#ifndef angle_offset
#define angle_offset 0.1979
#endif

// ------------------------- 辅助函数 -------------------------
inline double deg2rad(double deg) { return deg * M_PI / 180.0; }
inline double rad2deg(double rad) { return rad * 180.0 / M_PI; }

inline double sind(double deg) { return sin(deg2rad(deg)); }
inline double cosd(double deg) { return cos(deg2rad(deg)); }
inline double tand(double deg) { return tan(deg2rad(deg)); }
inline double asind(double x) { return rad2deg(asin(x)); }
inline double acosd(double x) { return rad2deg(acos(x)); }
inline double atand(double x) { return rad2deg(atan(x)); }

// ------------------------- 成员函数实现 -------------------------

void Ankle::printKinematicsResult(const AnkleInsKinematicsResult &result)
{
    std::cout << "r_A: ";
    for (const auto &vec : result.r_A) { printVector3d(vec); std::cout << " "; }
    std::cout << std::endl;
    std::cout << "r_B: ";
    for (const auto &vec : result.r_B) { printVector3d(vec); std::cout << " "; }
    std::cout << std::endl;
    std::cout << "r_C: ";
    for (const auto &vec : result.r_C) { printVector3d(vec); std::cout << " "; }
    std::cout << std::endl;
    std::cout << "r_bar: ";
    for (const auto &vec : result.r_bar) { printVector3d(vec); std::cout << " "; }
    std::cout << std::endl;
    std::cout << "r_rod: ";
    for (const auto &vec : result.r_rod) { printVector3d(vec); std::cout << " "; }
    std::cout << std::endl;
    std::cout << "THETA: " << result.THETA << std::endl;
}

double Ankle::calculate_f1(double x_deg, double y_deg) {
    double x = deg2rad(x_deg), y = deg2rad(y_deg);
    double sinx = sin(x), cosx = cos(x);
    double siny = sin(y), cosy = cos(y);

    double term1 = -43.5 * sinx + 43 * siny + 32.5 * cosx * cosy + 280;
    double term2 = 43 * cosy - 32.5 * siny;
    double atan_term = atand(term1 / term2);

    double term3 = -43.5 * cosx - 43 * sinx * siny - 32.5 * sinx * cosy + 43.5;
    double term4 = term2, term5 = term1;
    double sq_sum = term3*term3 + term4*term4 + term5*term5;
    double acos_arg = (sq_sum - 92707.25) / (86 * sqrt(term4*term4 + term5*term5));
    if (acos_arg > 1.0) acos_arg = 1.0;
    if (acos_arg < -1.0) acos_arg = -1.0;
    return atan_term - acosd(acos_arg);
}

double Ankle::calculate_f2(double x_deg, double y_deg) {
    double x = deg2rad(x_deg), y = deg2rad(y_deg);
    double sinx = sin(x), cosx = cos(x);
    double siny = sin(y), cosy = cos(y);

    double term1 = 43.5 * sinx + 43 * siny - 32.5 * cosx * cosy - 190;
    double term2 = 43 * cosy + 32.5 * siny;
    double atan_term = atand(term1 / term2);

    double term3 = 43.5 * cosx - 43 * sinx * siny + 32.5 * sinx * cosy - 43.5;
    double term4 = term2, term5 = term1;
    double sq_sum = term3*term3 + term4*term4 + term5*term5;
    double acos_arg = (sq_sum - 45457.25) / (86 * sqrt(term4*term4 + term5*term5));
    if (acos_arg > 1.0) acos_arg = 1.0;
    if (acos_arg < -1.0) acos_arg = -1.0;
    return -atan_term - acosd(acos_arg);
}

// ★ 关键修改：将传入公式的侧摆角取反，使电机输出方向符合右手定则
Eigen::Vector2d Ankle::calcThetaFromJointAngles(double roll_rad, double pitch_rad, bool leftLegFlag) const
{
    double pitch_deg = rad2deg(pitch_rad);
    double roll_deg = -rad2deg(roll_rad);   // 侧摆角取反，纠正方向

    double f1_deg, f2_deg;
    if (!leftLegFlag) { // 右腿
        f1_deg = -calculate_f1(pitch_deg, roll_deg);
        f2_deg = calculate_f2(pitch_deg, roll_deg);
    } else {           // 左腿
        f1_deg = calculate_f1(pitch_deg, -roll_deg);
        f2_deg = -calculate_f2(pitch_deg, -roll_deg);
    }
    return Eigen::Vector2d(deg2rad(f1_deg), deg2rad(f2_deg));
}

AnkleInsKinematicsResult Ankle::inverse_kinematics(double q_roll, double q_pitch, bool leftLegFlag)
{
    AnkleInsKinematicsResult result;
    result.THETA = calcThetaFromJointAngles(q_roll, q_pitch, leftLegFlag);

    double l_bar = 45;
    double l_spacing1 = 43, l_spacing2 = 43;
    double short_link_angle_0 = 6.65 * M_PI / 180;
    double long_link_angle_0 = 6.68 * M_PI / 180;
    if (!leftLegFlag) {
        short_link_angle_0 = M_PI - short_link_angle_0;
        long_link_angle_0 = M_PI - long_link_angle_0;
    }
    double r_B1_0_y = l_bar * cos(long_link_angle_0);
    double r_B1_0_z = 280 - l_bar * sin(long_link_angle_0);
    double r_B2_0_y = l_bar * cos(short_link_angle_0);
    double r_B2_0_z = 190 - l_bar * sin(short_link_angle_0);

    if (leftLegFlag) {
        l_spacing1 = -l_spacing1;
        l_spacing2 = -l_spacing2;
        r_B1_0_y = -r_B1_0_y;
        r_B2_0_y = -r_B2_0_y;
    }

    Eigen::Vector3d r_A1_0{-43.5, 0, 280};
    Eigen::Vector3d r_B1_0{-43.5, r_B1_0_y, r_B1_0_z};
    Eigen::Vector3d r_C1_0{-43.5, l_spacing1, -32.5};

    Eigen::Vector3d r_A2_0{-43.5, 0, 190};
    Eigen::Vector3d r_B2_0{-43.5, -r_B2_0_y, r_B2_0_z};
    Eigen::Vector3d r_C2_0{-43.5, -l_spacing2, -32.5};

    std::vector<Eigen::Vector3d> r_A_0 = {r_A1_0, r_A2_0};
    std::vector<Eigen::Vector3d> r_B_0 = {r_B1_0, r_B2_0};
    std::vector<Eigen::Vector3d> r_C_0 = {r_C1_0, r_C2_0};

    Eigen::Matrix3d R_y, R_x;
    R_y << cos(q_pitch), 0, sin(q_pitch),
           0, 1, 0,
           -sin(q_pitch), 0, cos(q_pitch);
    R_x << 1, 0, 0,
           0, cos(q_roll), -sin(q_roll),
           0, sin(q_roll), cos(q_roll);
    Eigen::Matrix3d x_rot = R_y * R_x;

    for (int i = 0; i < 2; i++) {
        Eigen::Vector3d r_A_i = r_A_0[i];
        Eigen::Vector3d r_C_i = x_rot * r_C_0[i];
        result.r_A.push_back(r_A_i);
        result.r_C.push_back(r_C_i);

        double theta_i = result.THETA[i];
        Eigen::Matrix3d R_x_theta;
        R_x_theta << 1, 0, 0,
                     0, cos(theta_i), -sin(theta_i),
                     0, sin(theta_i), cos(theta_i);
        Eigen::Vector3d r_AB_0 = r_B_0[i] - r_A_0[i];
        Eigen::Vector3d r_B_i = r_A_i + R_x_theta * r_AB_0;

        result.r_B.push_back(r_B_i);
        result.r_bar.push_back(r_B_i - r_A_i);
        result.r_rod.push_back(r_C_i - r_B_i);
    }
    return result;
}

std::vector<Eigen::MatrixXd> Ankle::jacobian(double roll, double pitch, bool leftLegFlag)
{
    const double eps = 1e-4;
    Eigen::MatrixXd J_joint2motor(2, 2);

    double pitch_plus = pitch + eps;
    AnkleInsKinematicsResult result_pitch_plus = inverse_kinematics(roll, pitch_plus, leftLegFlag);

    double pitch_minus = pitch - eps;
    AnkleInsKinematicsResult result_pitch_minus = inverse_kinematics(roll, pitch_minus, leftLegFlag);

    J_joint2motor.col(0) = (result_pitch_plus.THETA - result_pitch_minus.THETA) / (2 * eps);

    double roll_plus = roll + eps;
    AnkleInsKinematicsResult result_roll_plus = inverse_kinematics(roll_plus, pitch, leftLegFlag);

    double roll_minus = roll - eps;
    AnkleInsKinematicsResult result_roll_minus = inverse_kinematics(roll_minus, pitch, leftLegFlag);

    J_joint2motor.col(1) = (result_roll_plus.THETA - result_roll_minus.THETA) / (2 * eps);

    Eigen::MatrixXd J_motor2joint = J_joint2motor.inverse();

    std::vector<Eigen::MatrixXd> result;
    result.push_back(J_motor2joint);
    result.push_back(J_joint2motor);
    return result;
}
//////********************jacobian***************************//////
std::vector<Eigen::MatrixXd> Ankle::jacobian(const std::vector<Eigen::Vector3d> &r_C,
                   const std::vector<Eigen::Vector3d> &r_bar,
                   const std::vector<Eigen::Vector3d> &r_rod,
                   double q_pitch)
{
    // Assuming r_C, r_bar, r_rod are vectors of Eigen::Vector3d with at least 2 elements each
    static const Eigen::Vector3d s_unit(0, 1, 0);
    
    Eigen::Matrix<double, 2, 6> J_x;
    J_x << r_rod[0].transpose(), (r_C[0].cross(r_rod[0])).transpose(),
           r_rod[1].transpose(), (r_C[1].cross(r_rod[1])).transpose();

    Eigen::Matrix2d J_theta;
    J_theta << s_unit.dot(r_bar[0].cross(r_rod[0])), 0,
               0, s_unit.dot(r_bar[1].cross(r_rod[1]));
    
    Eigen::Matrix<double, 6, 2> J_q;
    J_q << 0, 0,
           0, 0,
           0, 0,
           0, cos(q_pitch),
           1, 0,
           0, -sin(q_pitch);

    Eigen::Matrix2d J_Temp = J_x * J_q;
    
    Eigen::PartialPivLU<Eigen::Matrix2d> lu_decomp(J_Temp);
    Eigen::PartialPivLU<Eigen::Matrix2d> lu_theta(J_theta);
    
    std::vector<Eigen::MatrixXd> J_ankle(2);
    J_ankle[0] = lu_decomp.solve(J_theta);
    J_ankle[1] = lu_theta.solve(J_Temp);
    
    return J_ankle;
}
std::pair<Eigen::Vector2d, std::vector<Eigen::MatrixXd>>
Ankle::getDecouple(double roll, double pitch, bool leftLegFlag)
{
    AnkleInsKinematicsResult kinematics = inverse_kinematics(roll, pitch, leftLegFlag);
    // 调用修改后的 jacobian 函数，传入关节角
    
    std::vector<Eigen::MatrixXd> Jac = jacobian(roll, pitch, leftLegFlag);
    return {kinematics.THETA, Jac};
}


//////********************forward kinematics*****************//////
AnkleForwardMappingResult Ankle::forwardKinematics(const Eigen::Vector2d &thetaRef, bool leftLegFlag)
{
    AnkleForwardMappingResult mapping_result;

    int count = 0;
    Eigen::Vector2d f_error{10, 10};
    Eigen::Vector2d x_c_k{0, 0};   // [pitch, roll] 注意顺序

    std::vector<Eigen::MatrixXd> Jac;

    while (f_error.norm() > 1e-3 && count < 100)
    {
        AnkleInsKinematicsResult kinematics = inverse_kinematics(x_c_k[1], x_c_k[0], leftLegFlag);
        // 使用修改后的 jacobian 函数
        Jac = jacobian(x_c_k[1], x_c_k[0], leftLegFlag);
        Eigen::MatrixXd J_motor2Joint = Jac[0];
        if (J_motor2Joint.hasNaN())
        {
            // std::cerr << "Ankle::forwardKinematics() Jac is nan!!" << std::endl;
            // std::cerr << "  roll x_c_k[1],pitch x_c_k[0] = " << x_c_k[1] << " , " << x_c_k[0] << std::endl;
            x_c_k << 0, 0;
#ifdef TARGET_MUJOCO
            exit(1);
#else
            mapping_result.count = -1;
            mapping_result.ankle_joint_ori = x_c_k;
            mapping_result.Jac = Jac;
            return mapping_result;
#endif
        }

        Eigen::Vector2d thetaCal = kinematics.THETA;
        f_error = thetaRef - thetaCal;
        x_c_k = x_c_k + J_motor2Joint * f_error;
        count++;
    }

    mapping_result.count = count;
    mapping_result.ankle_joint_ori = x_c_k;
    mapping_result.Jac = Jac;
    return mapping_result;
}
//////********************forward kinematics*****************//////

// from x to theta， from Serial to Parallel
void Ankle::getDecoupleTorque(Eigen::Matrix<double, -1, 1> &tau, Eigen::Matrix<double, -1, 1> &q)
{
    double rightPitch, rightRoll, leftPitch, leftRoll;
    rightPitch = q[10];
    rightRoll = q[11];
    leftPitch = q[4];
    leftRoll = q[5];

    /*after*/
    std::pair<Eigen::Vector2d, std::vector<Eigen::MatrixXd>> left, right; // 联立顺序：先right后left

    right = getDecouple(rightRoll, rightPitch, false);
    // Eigen::MatrixXd J_motor2Joint = Jac[0];
    // Eigen::MatrixXd J_Joint2motor = Jac[1];
    q.segment<2>(10) = right.first;
    tau.segment<2>(10) = right.second[1].transpose() * (tau.segment<2>(10));

    left = getDecouple(leftRoll, leftPitch, true);
    q.segment<2>(4) = left.first;
    tau.segment<2>(4) = left.second[1].transpose() * (tau.segment<2>(4));
    /*after*/
}

// from x to theta， from Serial to Parallel
// force control ,should input current pitch roll
//串联 → 并联

/*
四维向量分别对应
左腿pitch 左腿roll 右腿pitch 右腿roll
*/
void Ankle::getDecoupleQVT(Eigen::Vector4d &q, Eigen::Vector4d &vel, Eigen::Vector4d &tau)
{

    double rightPitch, rightRoll, leftPitch, leftRoll;
    
    leftPitch = q[0] +c_l_pitch_offset_rad; // rotation axis[0 1 0]
    leftRoll = q[1]+ c_l_roll_offset_rad;
    rightPitch = q[2] +c_r_pitch_offset_rad; // rotation axis [0 1 0]
    rightRoll = q[3] + c_r_roll_offset_rad;


    Eigen::Vector2d motor_left_offset_rad, motor_right_offset_rad;
    motor_left_offset_rad[0] = motor_l_up_offset_rad;
    motor_left_offset_rad[1] =  motor_l_down_offset_rad;
    motor_right_offset_rad [0] = motor_r_up_offset_rad;
    motor_right_offset_rad [1] =motor_r_down_offset_rad;

    std::pair<Eigen::Vector2d, std::vector<Eigen::MatrixXd>> left, right; // 联立顺序：先right后left

    right = getDecouple(rightRoll, rightPitch, false);
    q.segment<2>(2) = right.first-motor_right_offset_rad;
    vel.segment<2>(2) = right.second[1] * (vel.segment<2>(2));
    tau.segment<2>(2) = right.second[0].transpose() * (tau.segment<2>(2));


    left = getDecouple(leftRoll, leftPitch, true);
    q.segment<2>(0) = left.first -motor_left_offset_rad;
    vel.segment<2>(0) = left.second[1] * (vel.segment<2>(0));
    tau.segment<2>(0) = left.second[0].transpose() * (tau.segment<2>(0));

}
//并联 → 串联

/*
四维向量分别对应
左腿pitch 左腿roll 右腿pitch 右腿roll
*/
void Ankle::getForwardQVT(Eigen::Vector4d &q, Eigen::Vector4d &vel, Eigen::Vector4d &tau)
{



    Eigen::Vector2d motor_left_offset_rad, motor_right_offset_rad;
    motor_left_offset_rad[0] = motor_l_up_offset_rad;
    motor_left_offset_rad[1] =  motor_l_down_offset_rad;
    motor_right_offset_rad [0] = motor_r_up_offset_rad;
    motor_right_offset_rad [1] =motor_r_down_offset_rad;



    
    Eigen::Vector2d left_leg_ankle_motor = Eigen::Vector2d::Zero(2, 1);
    Eigen::Vector2d right_leg_ankle_motor = Eigen::Vector2d::Zero(2, 1);
    

    left_leg_ankle_motor = q.segment<2>(0)+ motor_left_offset_rad;
    right_leg_ankle_motor = q.segment<2>(2)+ motor_right_offset_rad;
    

    Eigen::Vector2d c_left_offset_rad, c_right_offset_rad;
    c_left_offset_rad[0] = c_l_pitch_offset_rad;
    c_left_offset_rad[1] =  c_l_roll_offset_rad;
    c_right_offset_rad [0] = c_r_pitch_offset_rad;
    c_right_offset_rad [1] =c_r_roll_offset_rad;

    AnkleForwardMappingResult right_leg_result = forwardKinematics(right_leg_ankle_motor, false);
    q.segment<2>(2) = right_leg_result.ankle_joint_ori - c_right_offset_rad; // 关节角 = 驱动角 - offset
    vel.segment<2>(2) = right_leg_result.Jac[0] * (vel.segment<2>(2));             // vel transfer from motor to ankle joint
    tau.segment<2>(2) = right_leg_result.Jac[1].transpose() * (tau.segment<2>(2)); // tau transfer from motor to ankle joint


    AnkleForwardMappingResult left_leg_result = forwardKinematics(left_leg_ankle_motor, true);
    q.segment<2>(0) = left_leg_result.ankle_joint_ori - c_left_offset_rad; // 关节角 = 驱动角 - offset
    vel.segment<2>(0) = left_leg_result.Jac[0] * (vel.segment<2>(0));             // vel transfer from motor to ankle joint
    tau.segment<2>(0) = left_leg_result.Jac[1].transpose() * (tau.segment<2>(0)); // tau transfer from motor to ankle joint

}