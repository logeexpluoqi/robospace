/**
 * @file test_models.h
 * @brief Shared test fixtures: robot models, a reference forward kinematics
 *        implementation independent of the library, and a numerical Jacobian
 *        based on central differences.
 *
 * Note: the reference implementation builds the transforms straight from the
 *       modified DH definition using Eigen's geometry module and never calls the
 *       library under test, which keeps the verification "implementation vs
 *       definition" independent.
 */

#ifndef ROBOSPACE_TEST_MODELS_H
#define ROBOSPACE_TEST_MODELS_H

#include <cmath>
#include <string>
#include <vector>

#include "robospace/robokinematic.hpp"

namespace robospace_test {

    using Link = robospace::RoboLink<double>;
    using Chain7 = robospace::RoboChain<6, 7, double, robospace::AngleUnit::DEG>;

    /**
     * @brief XBot7 test model: 7 revolute joints with link offsets 100/300/250/150 mm
     */
    inline std::vector<Link> xbot7Links()
    {
        return {
            { "L1", 0.0, 0.0, 100.0, 0.0, 0.0, { -360, 360 }, robospace::JointType::REVOLUTE },
            { "L2", 90.0, 0.0, 0.0, 0.0, 0.0, { -360, 360 }, robospace::JointType::REVOLUTE },
            { "L3", -90.0, 0.0, 300.0, 0.0, 0.0, { -360, 360 }, robospace::JointType::REVOLUTE },
            { "L4", 90.0, 0.0, 0.0, 0.0, 0.0, { -360, 360 }, robospace::JointType::REVOLUTE },
            { "L5", -90.0, 0.0, 250.0, 0.0, 0.0, { -360, 360 }, robospace::JointType::REVOLUTE },
            { "L6", 90.0, 0.0, 0.0, 0.0, 0.0, { -360, 360 }, robospace::JointType::REVOLUTE },
            { "L7", -90.0, 0.0, 150.0, 0.0, 0.0, { -360, 360 }, robospace::JointType::REVOLUTE }
        };
    }

    /**
     * @brief Reference implementation: modified DH forward kinematics
     *
     * T(0,n) = prod_i [ Rx(alpha_i) * Dx(a_i) * Rz(theta_i) * Dz(d_i) ]
     * revolute joint:  theta_i = q_i + theta_const_i + offset_i, d_i = d_const_i
     * prismatic joint: theta_i = theta_const_i, d_i = q_i + d_const_i + offset_i
     *
     * @param links link list
     * @param q_deg joint values (degrees for revolute joints, mm for prismatic ones)
     */
    inline Eigen::Matrix4d ref_fk(const std::vector<Link> &links, const Eigen::VectorXd &q_deg)
    {
        Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
        for(std::size_t i = 0; i < links.size(); ++i) {
            const Link &link = links[i];
            const bool revolute = (link.jtype() == robospace::JointType::REVOLUTE);

            const double alpha = link.alpha(robospace::AngleUnit::RAD);
            const double a = link.a();
            double theta, d;
            if(revolute) {
                theta = q_deg(static_cast<Eigen::Index>(i)) * M_PI / 180.0 +
                        link.theta(robospace::AngleUnit::RAD) + link.offset(robospace::AngleUnit::RAD);
                d = link.d();
            } else {
                theta = link.theta(robospace::AngleUnit::RAD);
                d = q_deg(static_cast<Eigen::Index>(i)) + link.d() + link.offset();
            }

            Eigen::Matrix4d A = Eigen::Matrix4d::Identity();
            A.block<3, 3>(0, 0) = Eigen::AngleAxisd(alpha, Eigen::Vector3d::UnitX()).toRotationMatrix();
            A.block<3, 1>(0, 3) = Eigen::Vector3d(a, 0.0, 0.0);

            Eigen::Matrix4d B = Eigen::Matrix4d::Identity();
            B.block<3, 3>(0, 0) = Eigen::AngleAxisd(theta, Eigen::Vector3d::UnitZ()).toRotationMatrix();
            B.block<3, 1>(0, 3) = Eigen::Vector3d(0.0, 0.0, d);

            T = T * A * B;
        }
        return T;
    }

    /**
     * @brief Numerical Jacobian by central differences
     *
     * The linear part is expressed in mm per joint unit (per radian for revolute joints,
     * per mm for prismatic ones); the angular part is the world frame angular velocity.
     *
     * @param chain kinematics chain under test
     * @param q joint values (angular unit DEG)
     * @param h difference step (angular unit)
     * @return 6 x LINK_NUM numerical Jacobian
     */
    template<typename ChainT, typename VecT>
    Eigen::Matrix<double, 6, Eigen::Dynamic> numericJacobian(ChainT &chain, const VecT &q, double h = 1e-4)
    {
        const int n = static_cast<int>(q.size());
        Eigen::Matrix<double, 6, Eigen::Dynamic> J(6, n);

        for(int i = 0; i < n; ++i) {
            VecT qp = q;
            VecT qm = q;
            qp(i) += h;
            qm(i) -= h;

            const Eigen::Matrix4d Tp = chain.tr(qp);
            const Eigen::Matrix4d Tm = chain.tr(qm);

            const bool revolute = (chain.links()[static_cast<std::size_t>(i)].jtype() ==
                                   robospace::JointType::REVOLUTE);
            // the difference is per radian for revolute joints and per mm for prismatic ones
            const double scale = revolute ? (180.0 / M_PI) : 1.0;

            J.block<3, 1>(0, i) = (Tp.block<3, 1>(0, 3) - Tm.block<3, 1>(0, 3)) / (2 * h) * scale;

            // the angular velocity must be referred to the MIDPOINT rotation R(q), i.e.
            // omega = vee(dR/dt * R(q)^T); using R(q+h) instead introduces an O(h) error
            const Eigen::Matrix3d R_mid = chain.tr(q).template block<3, 3>(0, 0);
            const Eigen::Matrix3d dR = (Tp.block<3, 3>(0, 0) - Tm.block<3, 3>(0, 0)) / (2 * h) * scale;
            const Eigen::Matrix3d W = dR * R_mid.transpose(); // skew-symmetric matrix
            J.block<3, 1>(3, i) = Eigen::Vector3d(W(2, 1), W(0, 2), W(1, 0));
        }
        return J;
    }

    /**
     * @brief Pseudo-random joint values with a fixed seed so tests stay reproducible
     */
    template<typename VecT>
    VecT randomJoints(int n, double amplitude, unsigned seed)
    {
        VecT q(n);
        unsigned state = seed * 2654435761u + 1u;
        for(int i = 0; i < n; ++i) {
            state = state * 1103515245u + 12345u;
            const double u = static_cast<double>((state >> 16) & 0x7fff) / 32767.0; // [0,1]
            q(i) = (2.0 * u - 1.0) * amplitude;
        }
        return q;
    }

} // namespace robospace_test

#endif // ROBOSPACE_TEST_MODELS_H
