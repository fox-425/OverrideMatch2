// #include "ekf.hpp"

// namespace EKF {
//   void update(double dx, double dy, double dRads) {
//     state(0) += dx;
//     state(1) += dy;
//     state(2) += dRads;

//     // Jacobian
//     Eigen::Matrix3d F = Eigen::Matrix3d::Identity();

//     F(0, 2) = -dy;
//     F(1, 2) = dx;

//     // Process noise covariance
//     Eigen::Matrix3d Q = Eigen::Matrix3d::Zero();

//     Q(0, 0) = 0.01 * std::fabs(dx) + 1e-6;;
//     Q(1, 1) = 0.01 * std::fabs(dy) + 1e-6;;
//     Q(2, 2) = 0.001 * std::fabs(dRads) + 1e-6;;

//     // Covariance prediction
//     P = F * P * F.transpose() + Q;
//   }

//   void updateRead(double dRads0) {
//     Eigen::Matrix<double, 5, 1> z;
//     z << Odom::dPos1(0), Odom::dPos1(1), Odom::dPos2(0), Odom::dPos2(1), dRads0;

//     Eigen::Matrix<double, 5, 3> H = Eigen::Matrix<double, 5, 3>::Zero();
//     H(0,0) = 1;
//     H(1,1) = 1;
//     H(2,0) = 1;
//     H(3,1) = 1;
//     H(4,2) = 1;

//     Eigen::Matrix<double, 5, 5> R = Eigen::Matrix<double, 5, 5>::Zero();
//     R(0,0) = 0.01;
//     R(1,1) = 0.01;
//     R(2,2) = 0.01;
//     R(3,3) = 0.01;
//     R(4,4) = 0.0005;

//     // Innovation
//     Eigen::Matrix<double, 5, 1> innovation = z - H * Odom::dPose;

//     // Innovation covariance
//     Eigen::Matrix<double, 5, 5> S = H * P * H.transpose() + R;
//     Eigen::Matrix<double, 3, 5> K = P * H.transpose() * S.inverse();

//     // State correction
//     state += K * innovation;

//     // Covariance correction
//     Eigen::Matrix3d I = Eigen::Matrix3d::Identity();
//     Eigen::Matrix3d IKH = I - K * H;

//     P = IKH * P * IKH.transpose() + K * R * K.transpose();
//   }
// }