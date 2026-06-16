#ifndef LI_INIT_H
#define LI_INIT_H

#include <cmath>
#include <deque>
#include <fstream>
#include <iostream>
#include <csignal>
#include <so3_math.h>
#include <Eigen/Eigen>
#include <condition_variable>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <common_lib.h>
#include <algorithm>
#include <ceres/ceres.h>
#include <sys/time.h>
#include <vector>
#include "matplotlibcpp.h"

#define FILE_DIR(name)     (string(string(ROOT_DIR) + "Log/"+ name))

namespace plt = matplotlibcpp;
using namespace std;
using namespace Eigen;

typedef Vector3d V3D;
typedef Matrix3d M3D;
const V3D STD_GRAV = V3D(0, 0, -G_m_s2);

template<typename T>
Eigen::Matrix<T, 3, 3> RPYtoRot(const T &roll, const T &pitch, const T &yaw) {
    using std::cos;
    using std::sin;
    const T cr = cos(roll);
    const T sr = sin(roll);
    const T cp = cos(pitch);
    const T sp = sin(pitch);
    const T cy = cos(yaw);
    const T sy = sin(yaw);

    Eigen::Matrix<T, 3, 3> R;
    R(0, 0) = cy * cp;
    R(0, 1) = cy * sp * sr - sy * cr;
    R(0, 2) = cy * sp * cr + sy * sr;
    R(1, 0) = sy * cp;
    R(1, 1) = sy * sp * sr + cy * cr;
    R(1, 2) = sy * sp * cr - cy * sr;
    R(2, 0) = -sp;
    R(2, 1) = cp * sr;
    R(2, 2) = cp * cr;
    return R;
}

// Lidar Inertial Initialization
// States needed by Initialization
struct CalibState {
    M3D rot_end;
    V3D ang_vel;
    V3D linear_vel;
    V3D ang_acc;
    V3D linear_acc;
    double timeStamp;

    CalibState() {
        rot_end = Eye3d;
        ang_vel = Zero3d;
        linear_vel = Zero3d;
        ang_acc = Zero3d;
        linear_acc = Zero3d;
        timeStamp = 0.0;
    };

    CalibState(const CalibState &b) {
        this->rot_end = b.rot_end;
        this->ang_vel = b.ang_vel;
        this->ang_acc = b.ang_acc;
        this->linear_vel = b.linear_vel;
        this->linear_acc = b.linear_acc;
        this->timeStamp = b.timeStamp;
    };

    CalibState operator*(const double &coeff) {
        CalibState a;
        a.ang_vel = this->ang_vel * coeff;
        a.ang_acc = this->ang_acc * coeff;
        a.linear_vel = this->linear_vel * coeff;
        a.linear_acc = this->linear_acc * coeff;
        return a;
    };

    CalibState &operator+=(const CalibState &b) {
        this->ang_vel += b.ang_vel;
        this->ang_acc += b.ang_acc;
        this->linear_vel += b.linear_vel;
        this->linear_acc += b.linear_acc;
        return *this;
    };

    CalibState &operator-=(const CalibState &b) {
        this->ang_vel -= b.ang_vel;
        this->ang_acc -= b.ang_acc;
        this->linear_vel -= b.linear_vel;
        this->linear_acc -= b.linear_acc;
        return *this;
    };

    CalibState &operator=(const CalibState &b) {
        this->ang_vel = b.ang_vel;
        this->ang_acc = b.ang_acc;
        this->linear_vel = b.linear_vel;
        this->linear_acc = b.linear_acc;
        return *this;
    };
};

struct Angular_Vel_Cost_only_Rot {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    Angular_Vel_Cost_only_Rot(V3D IMU_ang_vel_, V3D Lidar_ang_vel_) :
            IMU_ang_vel(IMU_ang_vel_), Lidar_ang_vel(Lidar_ang_vel_) {}

    template<typename T>
    bool operator()(const T *q, T *residual) const {
        Eigen::Matrix<T, 3, 1> IMU_ang_vel_T = IMU_ang_vel.cast<T>();
        Eigen::Matrix<T, 3, 1> Lidar_ang_vel_T = Lidar_ang_vel.cast<T>();
        Eigen::Quaternion<T> q_LI{q[0], q[1], q[2], q[3]};
        Eigen::Matrix<T, 3, 3> R_LI = q_LI.toRotationMatrix();  //Rotation
        Eigen::Matrix<T, 3, 1> resi = R_LI * Lidar_ang_vel_T - IMU_ang_vel_T;
        residual[0] = resi[0];
        residual[1] = resi[1];
        residual[2] = resi[2];
        return true;
    }

    static ceres::CostFunction *Create(const V3D IMU_ang_vel_, const V3D Lidar_ang_vel_) {
        return (new ceres::AutoDiffCostFunction<Angular_Vel_Cost_only_Rot, 3, 4>(
                new Angular_Vel_Cost_only_Rot(IMU_ang_vel_, Lidar_ang_vel_)));
    }

    V3D IMU_ang_vel;
    V3D Lidar_ang_vel;
};

struct Angular_Vel_Cost {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    Angular_Vel_Cost(V3D IMU_ang_vel_, V3D IMU_ang_acc_, V3D Lidar_ang_vel_, double deltaT_LI_) :
            IMU_ang_vel(IMU_ang_vel_), IMU_ang_acc(IMU_ang_acc_), Lidar_ang_vel(Lidar_ang_vel_),
            deltaT_LI(deltaT_LI_) {}

    template<typename T>
    bool operator()(const T *q, const T *b_g, const T *t, T *residual) const {
        //Known parameters used for Residual Construction
        Eigen::Matrix<T, 3, 1> IMU_ang_vel_T = IMU_ang_vel.cast<T>();
        Eigen::Matrix<T, 3, 1> IMU_ang_acc_T = IMU_ang_acc.cast<T>();
        Eigen::Matrix<T, 3, 1> Lidar_ang_vel_T = Lidar_ang_vel.cast<T>();
        T deltaT_LI_T{deltaT_LI};

        //Unknown Parameters, needed to be estimated
        Eigen::Quaternion<T> q_LI{q[0], q[1], q[2], q[3]};
        Eigen::Matrix<T, 3, 3> R_LI = q_LI.toRotationMatrix();  //Rotation
        Eigen::Matrix<T, 3, 1> bias_g{b_g[0], b_g[1], b_g[2]};  //Bias of gyroscope
        T td{t[0]};                                             //Time lag (IMU wtr Lidar)

        //Residual
        Eigen::Matrix<T, 3, 1> resi =
                R_LI * Lidar_ang_vel_T - IMU_ang_vel_T - (deltaT_LI_T + td) * IMU_ang_acc_T + bias_g;
        residual[0] = resi[0];
        residual[1] = resi[1];
        residual[2] = resi[2];
        return true;
    }

    static ceres::CostFunction *
    Create(const V3D IMU_ang_vel_, const V3D IMU_ang_acc_, const V3D Lidar_ang_vel_, const double deltaT_LI_) {
        return (new ceres::AutoDiffCostFunction<Angular_Vel_Cost, 3, 4, 3, 1>(
                new Angular_Vel_Cost(IMU_ang_vel_, IMU_ang_acc_, Lidar_ang_vel_, deltaT_LI_)));
    }

    V3D IMU_ang_vel;
    V3D IMU_ang_acc;
    V3D Lidar_ang_vel;
    double deltaT_LI;
};

struct Angular_Vel_Cost_Yaw {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    Angular_Vel_Cost_Yaw(V3D IMU_ang_vel_, V3D Lidar_ang_vel_, double fixed_roll_, double fixed_pitch_) :
            IMU_ang_vel(IMU_ang_vel_), Lidar_ang_vel(Lidar_ang_vel_),
            fixed_roll(fixed_roll_), fixed_pitch(fixed_pitch_) {}

    template<typename T>
    bool operator()(const T *yaw, T *residual) const {
        Eigen::Matrix<T, 3, 1> IMU_ang_vel_T = IMU_ang_vel.cast<T>();
        Eigen::Matrix<T, 3, 1> Lidar_ang_vel_T = Lidar_ang_vel.cast<T>();
        Eigen::Matrix<T, 3, 3> R_LI = RPYtoRot(T(fixed_roll), T(fixed_pitch), yaw[0]);
        Eigen::Matrix<T, 3, 1> resi = R_LI * Lidar_ang_vel_T - IMU_ang_vel_T;
        residual[0] = resi[0];
        residual[1] = resi[1];
        residual[2] = resi[2];
        return true;
    }

    static ceres::CostFunction *
    Create(const V3D IMU_ang_vel_, const V3D Lidar_ang_vel_, const double fixed_roll_, const double fixed_pitch_) {
        return (new ceres::AutoDiffCostFunction<Angular_Vel_Cost_Yaw, 3, 1>(
                new Angular_Vel_Cost_Yaw(IMU_ang_vel_, Lidar_ang_vel_, fixed_roll_, fixed_pitch_)));
    }

    V3D IMU_ang_vel;
    V3D Lidar_ang_vel;
    double fixed_roll;
    double fixed_pitch;
};

struct Angular_Vel_Cost_Yaw_Bias_Time {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    Angular_Vel_Cost_Yaw_Bias_Time(V3D IMU_ang_vel_, V3D IMU_ang_acc_, V3D Lidar_ang_vel_, double deltaT_LI_,
                                   double fixed_roll_, double fixed_pitch_) :
            IMU_ang_vel(IMU_ang_vel_), IMU_ang_acc(IMU_ang_acc_), Lidar_ang_vel(Lidar_ang_vel_),
            deltaT_LI(deltaT_LI_), fixed_roll(fixed_roll_), fixed_pitch(fixed_pitch_) {}

    template<typename T>
    bool operator()(const T *yaw, const T *b_g, const T *t, T *residual) const {
        Eigen::Matrix<T, 3, 1> IMU_ang_vel_T = IMU_ang_vel.cast<T>();
        Eigen::Matrix<T, 3, 1> IMU_ang_acc_T = IMU_ang_acc.cast<T>();
        Eigen::Matrix<T, 3, 1> Lidar_ang_vel_T = Lidar_ang_vel.cast<T>();
        T deltaT_LI_T{deltaT_LI};

        Eigen::Matrix<T, 3, 3> R_LI = RPYtoRot(T(fixed_roll), T(fixed_pitch), yaw[0]);
        Eigen::Matrix<T, 3, 1> bias_g{b_g[0], b_g[1], b_g[2]};
        T td{t[0]};

        Eigen::Matrix<T, 3, 1> resi =
                R_LI * Lidar_ang_vel_T - IMU_ang_vel_T - (deltaT_LI_T + td) * IMU_ang_acc_T + bias_g;
        residual[0] = resi[0];
        residual[1] = resi[1];
        residual[2] = resi[2];
        return true;
    }

    static ceres::CostFunction *
    Create(const V3D IMU_ang_vel_, const V3D IMU_ang_acc_, const V3D Lidar_ang_vel_, const double deltaT_LI_,
           const double fixed_roll_, const double fixed_pitch_) {
        return (new ceres::AutoDiffCostFunction<Angular_Vel_Cost_Yaw_Bias_Time, 3, 1, 3, 1>(
                new Angular_Vel_Cost_Yaw_Bias_Time(IMU_ang_vel_, IMU_ang_acc_, Lidar_ang_vel_, deltaT_LI_,
                                                   fixed_roll_, fixed_pitch_)));
    }

    V3D IMU_ang_vel;
    V3D IMU_ang_acc;
    V3D Lidar_ang_vel;
    double deltaT_LI;
    double fixed_roll;
    double fixed_pitch;
};

struct Circular_Accel_Yaw_Cost {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    Circular_Accel_Yaw_Cost(CalibState LidarState_, V3D IMU_linear_acc_,
                            double fixed_roll_, double fixed_pitch_, V3D fixed_T_LI_) :
            LidarState(LidarState_), IMU_linear_acc(IMU_linear_acc_),
            fixed_roll(fixed_roll_), fixed_pitch(fixed_pitch_), fixed_T_LI(fixed_T_LI_) {}

    template<typename T>
    bool operator()(const T *yaw, const T *q, const T *b_a, T *residual) const {
        Eigen::Matrix<T, 3, 3> R_LL0_T = LidarState.rot_end.cast<T>();
        Eigen::Matrix<T, 3, 1> IMU_linear_acc_T = IMU_linear_acc.cast<T>();
        Eigen::Matrix<T, 3, 1> Lidar_linear_acc_T = LidarState.linear_acc.cast<T>();
        Eigen::Matrix<T, 3, 1> T_LI_T = fixed_T_LI.cast<T>();

        Eigen::Matrix<T, 3, 3> R_LI = RPYtoRot(T(fixed_roll), T(fixed_pitch), yaw[0]);
        Eigen::Quaternion<T> q_GL0{q[0], q[1], q[2], q[3]};
        Eigen::Matrix<T, 3, 3> R_GL0 = q_GL0.toRotationMatrix();
        Eigen::Matrix<T, 3, 1> bias_aL{b_a[0], b_a[1], b_a[2]};

        Eigen::Matrix<T, 3, 1> T_IL_T = -R_LI.transpose() * T_LI_T;

        M3D Lidar_omg_SKEW, Lidar_angacc_SKEW;
        Lidar_omg_SKEW << SKEW_SYM_MATRX(LidarState.ang_vel);
        Lidar_angacc_SKEW << SKEW_SYM_MATRX(LidarState.ang_acc);
        M3D Jacob_trans = Lidar_omg_SKEW * Lidar_omg_SKEW + Lidar_angacc_SKEW;
        Eigen::Matrix<T, 3, 3> Jacob_trans_T = Jacob_trans.cast<T>();

        Eigen::Matrix<T, 3, 1> resi = R_LL0_T * R_LI.transpose() * IMU_linear_acc_T
                                      - R_LL0_T * bias_aL
                                      + R_GL0 * STD_GRAV
                                      - Lidar_linear_acc_T
                                      - R_LL0_T * Jacob_trans_T * T_IL_T;

        residual[0] = resi[0];
        residual[1] = resi[1];
        residual[2] = resi[2];
        return true;
    }

    static ceres::CostFunction *Create(const CalibState LidarState_, const V3D IMU_linear_acc_,
                                       const double fixed_roll_, const double fixed_pitch_, const V3D fixed_T_LI_) {
        return (new ceres::AutoDiffCostFunction<Circular_Accel_Yaw_Cost, 3, 1, 4, 3>(
                new Circular_Accel_Yaw_Cost(LidarState_, IMU_linear_acc_, fixed_roll_, fixed_pitch_, fixed_T_LI_)));
    }

    CalibState LidarState;
    V3D IMU_linear_acc;
    double fixed_roll;
    double fixed_pitch;
    V3D fixed_T_LI;
};

struct Planar_Yaw_Accel_Cost {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    Planar_Yaw_Accel_Cost(CalibState LidarState_, V3D IMU_linear_acc_, V3D static_acc_mean_,
                          double fixed_roll_, double fixed_pitch_, V3D fixed_T_LI_,
                          V3D horizontal_axis_1_, V3D horizontal_axis_2_) :
            LidarState(LidarState_), IMU_linear_acc(IMU_linear_acc_), static_acc_mean(static_acc_mean_),
            fixed_roll(fixed_roll_), fixed_pitch(fixed_pitch_), fixed_T_LI(fixed_T_LI_),
            horizontal_axis_1(horizontal_axis_1_), horizontal_axis_2(horizontal_axis_2_) {}

    template<typename T>
    bool operator()(const T *yaw, T *residual) const {
        Eigen::Matrix<T, 3, 3> R_L0L = LidarState.rot_end.cast<T>();
        Eigen::Matrix<T, 3, 1> imu_dynamic_acc =
                (IMU_linear_acc - static_acc_mean).cast<T>();
        Eigen::Matrix<T, 3, 1> lidar_linear_acc = LidarState.linear_acc.cast<T>();
        Eigen::Matrix<T, 3, 1> T_LI_T = fixed_T_LI.cast<T>();
        Eigen::Matrix<T, 3, 1> axis_1 = horizontal_axis_1.cast<T>();
        Eigen::Matrix<T, 3, 1> axis_2 = horizontal_axis_2.cast<T>();

        Eigen::Matrix<T, 3, 3> R_LI = RPYtoRot(T(fixed_roll), T(fixed_pitch), yaw[0]);
        Eigen::Matrix<T, 3, 1> T_IL = -R_LI.transpose() * T_LI_T;

        M3D Lidar_omg_SKEW, Lidar_angacc_SKEW;
        Lidar_omg_SKEW << SKEW_SYM_MATRX(LidarState.ang_vel);
        Lidar_angacc_SKEW << SKEW_SYM_MATRX(LidarState.ang_acc);
        M3D Jacob_trans = Lidar_omg_SKEW * Lidar_omg_SKEW + Lidar_angacc_SKEW;
        Eigen::Matrix<T, 3, 3> Jacob_trans_T = Jacob_trans.cast<T>();

        Eigen::Matrix<T, 3, 1> resi =
                R_L0L * R_LI.transpose() * imu_dynamic_acc
                - lidar_linear_acc
                - R_L0L * Jacob_trans_T * T_IL;

        residual[0] = axis_1.dot(resi);
        residual[1] = axis_2.dot(resi);
        return true;
    }

    static ceres::CostFunction *Create(const CalibState LidarState_, const V3D IMU_linear_acc_,
                                       const V3D static_acc_mean_, const double fixed_roll_,
                                       const double fixed_pitch_, const V3D fixed_T_LI_,
                                       const V3D horizontal_axis_1_, const V3D horizontal_axis_2_) {
        return (new ceres::AutoDiffCostFunction<Planar_Yaw_Accel_Cost, 2, 1>(
                new Planar_Yaw_Accel_Cost(LidarState_, IMU_linear_acc_, static_acc_mean_,
                                          fixed_roll_, fixed_pitch_, fixed_T_LI_,
                                          horizontal_axis_1_, horizontal_axis_2_)));
    }

    CalibState LidarState;
    V3D IMU_linear_acc;
    V3D static_acc_mean;
    double fixed_roll;
    double fixed_pitch;
    V3D fixed_T_LI;
    V3D horizontal_axis_1;
    V3D horizontal_axis_2;
};

struct Linear_acc_Cost {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    Linear_acc_Cost(CalibState LidarState_, M3D R_LI_, V3D IMU_linear_acc_) :
            LidarState(LidarState_), R_LI(R_LI_), IMU_linear_acc(IMU_linear_acc_) {}

    template<typename T>
    bool operator()(const T *q, const T *b_a, const T *trans, T *residual) const {
        //Known parameters used for Residual Construction
        Eigen::Matrix<T, 3, 3> R_LL0_T = LidarState.rot_end.cast<T>();
        Eigen::Matrix<T, 3, 3> R_LI_T_transpose = R_LI.transpose().cast<T>();
        Eigen::Matrix<T, 3, 1> IMU_linear_acc_T = IMU_linear_acc.cast<T>();
        Eigen::Matrix<T, 3, 1> Lidar_linear_acc_T = LidarState.linear_acc.cast<T>();

        //Unknown Parameters, needed to be estimated
        Eigen::Quaternion<T> q_GL0{q[0], q[1], q[2], q[3]};
        Eigen::Matrix<T, 3, 3> R_GL0 = q_GL0.toRotationMatrix();   //Rotation from Gravitational to First Lidar frame
        Eigen::Matrix<T, 3, 1> bias_aL{b_a[0], b_a[1], b_a[2]};    //Bias of Linear acceleration
        Eigen::Matrix<T, 3, 1> T_IL{trans[0], trans[1], trans[2]}; //Translation of I-L (IMU wtr Lidar)

        //Residual Construction
        M3D Lidar_omg_SKEW, Lidar_angacc_SKEW;
        Lidar_omg_SKEW << SKEW_SYM_MATRX(LidarState.ang_vel);
        Lidar_angacc_SKEW << SKEW_SYM_MATRX(LidarState.ang_acc);
        M3D Jacob_trans = Lidar_omg_SKEW * Lidar_omg_SKEW + Lidar_angacc_SKEW;
        Eigen::Matrix<T, 3, 3> Jacob_trans_T = Jacob_trans.cast<T>();

        Eigen::Matrix<T, 3, 1> resi = R_LL0_T * R_LI_T_transpose * IMU_linear_acc_T - R_LL0_T * bias_aL
                                      + R_GL0 * STD_GRAV - Lidar_linear_acc_T - R_LL0_T * Jacob_trans_T * T_IL;

        residual[0] = resi[0];
        residual[1] = resi[1];
        residual[2] = resi[2];
        return true;
    }

    static ceres::CostFunction *Create(const CalibState LidarState_, const M3D R_LI_, const V3D IMU_linear_acc_) {
        return (new ceres::AutoDiffCostFunction<Linear_acc_Cost, 3, 4, 3, 3>(
                new Linear_acc_Cost(LidarState_, R_LI_, IMU_linear_acc_)));
    }

    CalibState LidarState;
    M3D R_LI;
    V3D IMU_linear_acc;
};


class LI_Init {
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    ofstream fout_LiDAR_meas, fout_IMU_meas, fout_before_filt_IMU, fout_before_filt_Lidar, fout_acc_cost, fout_after_rot;
    double data_accum_length;

    LI_Init();

    ~LI_Init();

    struct Butterworth {
        //Coefficients of 6 order butterworth low pass filter, omega = 0.15
        double Coeff_b[7] = {0.000076, 0.000457, 0.001143, 0.001524, 0.0011, 0.000457, 0.000076};
        double Coeff_a[7] = {1.0000, -4.182389, 7.491611, -7.313596, 4.089349, -1.238525, 0.158428};
        int Coeff_size = 7;
        int extend_num = 0;
    };


    void plot_result();

    void push_ALL_IMU_CalibState(const sensor_msgs::msg::Imu::ConstSharedPtr msg, const double &mean_acc_norm);

    void push_IMU_CalibState(const V3D &omg, const V3D &acc, const double &timestamp);

    void push_Lidar_CalibState(const M3D &rot, const V3D &omg, const V3D &linear_vel, const double &timestamp);

    void downsample_interpolate_IMU(const double &move_start_time);

    void central_diff();

    void xcorr_temporal_init(const double &odom_freq);

    void IMU_time_compensate(const double &lag_time, const bool &is_discard);

    void acc_interpolate();

    void Butter_filt(const deque<CalibState> &signal_in, deque<CalibState> &signal_out);

    void zero_phase_filt(const deque<CalibState> &signal_in, deque<CalibState> &signal_out);

    void cut_sequence_tail();

    void set_IMU_state(const deque<CalibState> &IMU_states);

    void set_Lidar_state(const deque<CalibState> &Lidar_states);

    void set_states_2nd_filter(const deque<CalibState> &IMU_states, const deque<CalibState> &Lidar_states);

    void normalize_acc(deque<CalibState> &signal_in);

    bool data_sufficiency_assess(MatrixXd &Jacobian_rot, int &frame_num, V3D &lidar_omg, int &orig_odom_freq,
                                 int &cut_frame_num);

    void solve_Rotation_only();

    void solve_Rot_bias_gyro(double &timediff_imu_wrt_lidar);

    void solve_Rotation_fixed_rp();

    void solve_Rot_bias_gyro_fixed_rp(double &timediff_imu_wrt_lidar);

    void solve_Yaw_circular_accel();

    void solve_trans_biasacc_grav();

    void LI_Initialization(int &orig_odom_freq, int &cut_frame_num, double &timediff_imu_wrt_lidar,
                           const double &move_start_time);

    void printProgress(double percentage, int axis);

    void clear();

    void fout_before_filter();

    void print_initialization_result(double &time_L_I, M3D &R_L_I, V3D &p_L_I, V3D &bias_g, V3D &bias_a, V3D gravity);

    void set_rotation_calibration_mode(const string &mode, const V3D &fixed_rpy_rad, const double &yaw_initial_rad);

    void set_translation_calibration(const bool &estimate_translation, const V3D &fixed_T_LI);

    void estimate_static_imu_state(const double &move_start_time);

    void set_yaw_residual_evaluation(const bool &enable, const double &range_deg, const double &step_deg);

    void evaluate_yaw_residuals(const string &result_tag = "init");

    void evaluate_yaw_residuals(const string &result_tag, const M3D &R_LI_eval, const V3D &T_LI_eval,
                                const V3D &gyro_bias_eval, const V3D &acc_bias_eval,
                                const V3D &gravity_eval);

    inline double get_lag_time_1() {
        return time_lag_1;
    }

    inline double get_lag_time_2() {
        return time_lag_2;
    }

    inline double get_total_time_lag() {
        return time_delay_IMU_wtr_Lidar;
    }

    inline V3D get_Grav_L0() {
        return Grav_L0;
    }

    inline M3D get_R_LI() {
        return Rot_Lidar_wrt_IMU;
    }

    inline V3D get_T_LI() {
        return Trans_Lidar_wrt_IMU;
    }

    inline V3D get_gyro_bias() {
        return gyro_bias;
    }

    inline V3D get_acc_bias() {
        return acc_bias;
    }

    inline void IMU_buffer_clear() {
        IMU_state_group_ALL.clear();
    }

    deque<CalibState> get_IMU_state() {
        return IMU_state_group;
    }

    deque<CalibState> get_Lidar_state() {
        return Lidar_state_group;
    }

    void IMU_state_group_ALL_pop_front(){
        IMU_state_group_ALL.pop_front();
    }

    void Lidar_state_group_pop_front(){
        Lidar_state_group.pop_front();
    }

    int IMU_state_group_ALL_size(){
        return IMU_state_group_ALL.size();
    }

    int Lidar_state_group_size(){
        return Lidar_state_group.size();
    }

private:
    deque<CalibState> IMU_state_group;
    deque<CalibState> Lidar_state_group;
    deque<CalibState> IMU_state_group_ALL;


    /// Parameters needed to be calibrated
    M3D Rot_Grav_wrt_Init_Lidar;  // Rotation from inertial frame G to initial Lidar frame L_0
    V3D Grav_L0;                  // Gravity vector in the initial Lidar frame L_0
    M3D Rot_Lidar_wrt_IMU;        // Rotation from Lidar frame L to IMU frame I
    V3D Trans_Lidar_wrt_IMU;      // Translation from Lidar frame L to IMU frame I
    V3D gyro_bias;                // gyro bias
    V3D acc_bias;                 // acc bias
    double time_delay_IMU_wtr_Lidar; //(Soft) time delay between IMU and Lidar = time_lag_1 + time_lag_2
    double time_lag_1;            //Time offset estimated by cross-correlation
    double time_lag_2;            //Time offset estimated by unified optimization
    int lag_IMU_wtr_Lidar;        //positive: timestamp of IMU is larger than that of LiDAR
    string rotation_calib_mode;    // full, fixed_rp, yaw_circular
    V3D fixed_R_LI_rpy;
    V3D fixed_T_LI_config;
    V3D static_acc_mean;
    V3D static_gyr_mean;
    double yaw_initial;
    bool estimate_T_LI;
    bool static_imu_valid;
    bool yaw_residual_eval_enable;
    double yaw_residual_eval_range_deg;
    double yaw_residual_eval_step_deg;
    int static_imu_count;
};

#endif
