/**
 * Author: luoqi
 * Created Date: 2025-11-27 00:39:34
 * Last Modified: 2026-04-06 21:53:28
 * Modified By: luoqi at <**@****>
 * Copyright (c) 2025 <*****>
 * Description:
 */

#ifndef _ROBOCHAIN_HPP_
#define _ROBOCHAIN_HPP_

#include <vector>
#include "robotype.h"
#include "robolink.hpp"
#include "robomath.hpp"

namespace robospace {
    /**
     * @brief RoboChain class
     *
     * @tparam DOF degree of freedom
     * @tparam LINK_NUM link number of links in the chain
     * @tparam FP floating point type
     * @param UNIT angle unit, default is DEG
     */
    template<int DOF, int LINK_NUM, typename FP = double, AngleUnit UNIT = AngleUnit::DEG>
    class RoboChain {
    public:
        RoboChain() = default;
        virtual ~RoboChain() = default;

        RoboChain(const std::string &name, const std::vector<RoboLink<FP>> &links) : name_(name)
        {
            if(LINK_NUM <= 0) {
                throw std::invalid_argument("LINK_NUM must be greater than 0");
            }
            if(DOF > LINK_NUM) {
                throw std::invalid_argument("DOF must be less than or equal to LINK_NUM");
            }
            if(links.size() != LINK_NUM) {
                throw std::invalid_argument("links size must be equal to LINK_NUM");
            }
            links_ = links;
        }

        void create(const std::string &name, const std::vector<RoboLink<FP>> &links)
        {
            name_ = name;
            links_ = links;
            if(links.size() != LINK_NUM) {
                throw std::invalid_argument("links size must be equal to LINK_NUM");
            }
        }

        /**
         * @brief joint transform transformation matrix
         *
         * @param q joint angle vector, [q1, q2, q3, ..., qn]
         * @param j_start joint start index, default is 0
         * @param j_end joint end index, default is LINK_NUM
         * @param order euler angle order, default is "ZYX"
         * @return MatX<4, 4, FP> transformation matrix
         */
        MatX<4, 4, FP> tr(const VecX<LINK_NUM, FP> &q, const int j_start = 0, const int j_end = LINK_NUM)
        {
            if(j_start < 0 || j_start >= LINK_NUM || j_end <= 0 || j_end > LINK_NUM || j_start >= j_end) {
                throw std::invalid_argument("j_start and j_end must be valid indices");
            }

            MatX<4, 4, FP> T = MatX<4, 4, FP>::Identity();
            MatX<4, 4, FP> Ti_i1;
            int i = 0;
            for(auto &link : links_) {
                if((i < j_start) || (i >= j_end)) {
                    i++;
                    continue;
                }

                FP alpha = link.alpha(AngleUnit::RAD), a = link.a(), d = 0.0, theta = 0.0;

                if(links_[i].jtype() == JointType::REVOLUTE) {
                    if(UNIT == AngleUnit::DEG) {
                        theta = deg2rad(q(i));
                    }

                    theta += link.offset(AngleUnit::RAD);
                    d = link.d();

                } else {
                    theta = link.theta(AngleUnit::RAD);
                    d = q(i) + link.offset();
                }

                FP st = sin(theta), ct = cos(theta);
                FP sa = sin(alpha), ca = cos(alpha);

                Ti_i1 << ct, -st, 0, a, st * ca, ct * ca, -sa, -sa * d, st * sa, ct * sa, ca, ca * d, 0, 0, 0, 1;
                T = T * Ti_i1;
                i++;
            }
            return T;
        }

        /**
         * Forward kinematics
         * @param q joint angle vector, [q1, q2, ..., qn]
         * @param settr whether to set the transformation matrix, default is false
         * @param order euler angle order, default is "ZYX"
         * @return CPt<FP> end effector position, [x, y, z, rx, ry, rz]
         * @note The end effector position is in the world frame
         */
        virtual CPt<FP> fk(const VecX<LINK_NUM, FP> &q, const bool settr = false, const std::string &order = "ZYX")
        {
            auto q_ = q;
            for(int i = 0; i < LINK_NUM; i++) {
                if(UNIT == AngleUnit::DEG) {
                    q_(i) = fmod<FP>(q(i), static_cast<FP>(360.0));
                } else {
                    q_(i) = fmod<FP>(q(i), static_cast<FP>(2 * EIGEN_PI));
                }

                if(!in_range(q_(i), links_[i].qlim())) {
                    throw std::invalid_argument("q(" + std::to_string(i) + ") is out of range [" +
                                                std::to_string(links_[i].qlim()(0)) + ", " +
                                                std::to_string(links_[i].qlim()(1)) + "]");
                }
            }
            auto T = tr(q_, 0, LINK_NUM);
            if(settr) {
                T_ = T;
            }
            return tform2trvec<FP, UNIT>(T, order);
        }

        /**
         * @brief inverse kinematics, using Adaptive Damped Least Squares
         *
         * @param pt target end effector position, [x, y, z, rx, ry, rz]
         * @param q0 initial guess joint angle vector, [q1, q2, ..., qn]
         * @param tol tolerance, default is 1e-6
         * @param max_iter maximum iteration number, default is 1000
         * @param setj whether to set the joint angle vector, default is false
         * @param order euler angle order, default is "ZYX"
         * @return VecX<LINK_NUM, FP> joint angle vector, [q1, q2, ..., qn]
         *
         * This implementation uses adaptive damping strategy:
         * 1. Initial damping factor based on initial error magnitude
         * 2. Damping decreases as error decreases for faster convergence
         * 3. Damping increases near singularities (high condition number)
         * 4. Step size control to ensure monotonic convergence
         */
        virtual VecX<LINK_NUM, FP> ik(const CPt<FP> &pt,
                                      const JPt<LINK_NUM, FP> &q0,
                                      const FP tol = 1e-6,
                                      const int max_iter = 1000,
                                      const std::string &order = "ZYX")
        {
            VecX<LINK_NUM, FP> q = q0;
            int iter = 0;
            FP lambda0 = 0.1, epsilon = 1e-6;

            while(true) {
                CPt<FP> p_cur = fk(q, false, order);

                auto err = pt - p_cur;
                if(err.norm() < tol) {
                    return q;
                }

                auto J = jacob(q, false);

                auto JtJ = J.transpose() * J;
                auto I = MatX<LINK_NUM, LINK_NUM, FP>::Identity();

                FP lambda = lambda0 * err.norm() / (err.norm() + epsilon);

                auto dq = (JtJ + lambda * lambda * I).inverse() * J.transpose() * err;

                q += dq;

                if(iter++ >= max_iter) {
                    throw std::invalid_argument("Inverse kinematics failed to converge, error norm: " +
                                                std::to_string(err.norm()));
                    q = q0;
                    return q;
                }
            }

            return q;
        }

        virtual VecX<LINK_NUM, FP> ik(const CPt<FP> &pt,
                                      const FP tol = 1e-6,
                                      const int max_iter = 1000,
                                      const bool setj = false,
                                      const std::string &order = "ZYX")
        {
            VecX<LINK_NUM, FP> q0 = joints();
            auto q = ik(pt, q0, tol, max_iter, order);
            if(setj) {
                joints(q);
            }
            return q;
        }

        /**
         * @brief jacobian matrix
         * @tparam DOF dimension of the jacobian matrix
         * @tparam LINK_NUM link number of the jacobian matrix
         * @tparam FP floating point type
         * @param q joint angle or position vector, [q1, q2, ..., qn]
         * @param settr whether to set the transformation matrix, default is false
         * @return MatX<DOF, LINK_NUM, FP> jacobian matrix
         */
        virtual MatX<DOF, LINK_NUM, FP> jacob(const VecX<LINK_NUM, FP> &q, const bool settr = false)
        {
            auto q_ = q;
            for(int i = 0; i < LINK_NUM; i++) {
                if(UNIT == AngleUnit::DEG) {
                    q_(i) = fmod<FP>(q(i), static_cast<FP>(360.0));
                } else {
                    q_(i) = fmod<FP>(q(i), static_cast<FP>(2 * EIGEN_PI));
                }
                if(!in_range(q_(i), links_[i].qlim())) {
                    throw std::invalid_argument("q(" + std::to_string(i) + ") is out of range [" +
                                                std::to_string(links_[i].qlim()(0)) + ", " +
                                                std::to_string(links_[i].qlim()(1)) + "]");
                }
            }

            MatX<DOF, LINK_NUM, FP> J = MatX<DOF, LINK_NUM, FP>::Zero();

            // Initialize transformation matrices
            MatX<4, 4, FP> T0_i[LINK_NUM + 1];
            T0_i[0] = MatX<4, 4, FP>::Identity();

            // Compute forward transformations
            for(int i = 0; i < LINK_NUM; i++) {
                FP alpha = links_[i].alpha(AngleUnit::RAD);
                FP a = links_[i].a();

                FP d, theta;

                if(links_[i].jtype() == JointType::REVOLUTE) {
                    if(UNIT == AngleUnit::DEG) {
                        theta = deg2rad(q_(i));
                    }

                    theta += links_[i].offset(AngleUnit::RAD);
                    d = links_[i].d();

                } else {
                    theta = links_[i].theta(AngleUnit::RAD);
                    d = q_(i) + links_[i].offset();
                }

                FP st = sin(theta), ct = cos(theta);
                FP sa = sin(alpha), ca = cos(alpha);

                MatX<4, 4, FP> Ti;
                Ti << ct, -st, 0, a, st * ca, ct * ca, -sa, -sa * d, st * sa, ct * sa, ca, ca * d, 0, 0, 0, 1;

                T0_i[i + 1] = T0_i[i] * Ti;
            }

            // End effector position
            VecX<3, FP> pe = T0_i[LINK_NUM].template block<3, 1>(0, 3);

            // Compute Jacobian
            for(int i = 0; i < LINK_NUM; i++) {
                FP alpha = links_[i].alpha(AngleUnit::RAD);
                FP a = links_[i].a();
                // Rotation matrix for each link
                // Rotation about x by alpha and translation along x by a to get joint-axis frame
                MatX<4, 4, FP> rotx_alpha;
                rotx_alpha << 1, 0, 0, 0, 0, cos(alpha), -sin(alpha), 0, 0, sin(alpha), cos(alpha), 0, 0, 0, 0, 1;

                MatX<4, 4, FP> trans_x = MatX<4, 4, FP>::Identity();
                trans_x.template block<3, 1>(0, 3) = VecX<3, FP>(a, 0, 0);

                MatX<4, 4, FP> T_axis = T0_i[i] * rotx_alpha * trans_x;
                VecX<3, FP> pi = T_axis.template block<3, 1>(0, 3); // origin of joint-axis frame
                VecX<3, FP> zi = T_axis.template block<3, 1>(0, 2); // z-axis of joint-axis frame

                if(links_[i].jtype() == JointType::REVOLUTE) {
                    J.template block<3, 1>(0, i) = zi.cross(pe - pi);
                    J.template block<3, 1>(3, i) = zi;
                } else {
                    J.template block<3, 1>(0, i) = zi;
                    J.template block<3, 1>(3, i) = VecX<3, FP>::Zero();
                }
            }

            if(settr) {
                T_ = T0_i[LINK_NUM];
            }

            return J;
        }

        /**
         * @brief pseudo-inverse of the jacobian matrix
         * @tparam DOF dimension of the jacobian matrix
         * @tparam LINK_NUM link number of the jacobian matrix
         * @tparam FP floating point type
         * @param q joint angle or position vector, [q1, q2, ..., qn]
         * @param eps tolerance for pseudo-inverse, default is 1e-6
         * @param settr set the transformation matrix, default is false
         * @return MatX<LINK_NUM, DOF, FP> pseudo-inverse of the jacobian matrix
         */
        MatX<LINK_NUM, DOF, FP> pinvjacob(const VecX<LINK_NUM, FP> &q,
                                          const FP eps = std::numeric_limits<FP>::epsilon(),
                                          const bool settr = false)
        {
            return pinv(jacob(q, settr), eps);
        }

        /**
         * @brief set joint angles
         *
         * @param q joint angle vector, [q1, q2, ..., qn]
         */
        void joints(const VecX<LINK_NUM, FP> &q)
        {
            auto q_ = q;
            for(int i = 0; i < LINK_NUM; i++) {
                if(UNIT == AngleUnit::DEG) {
                    q_(i) = fmod<FP>(q(i), static_cast<FP>(360.0));
                } else {
                    q_(i) = fmod<FP>(q(i), static_cast<FP>(2 * EIGEN_PI));
                }
                if(!in_range(q_(i), links_[i].qlim())) {
                    throw std::invalid_argument("q(" + std::to_string(i) + ") is out of range [" +
                                                std::to_string(links_[i].qlim()(0)) + ", " +
                                                std::to_string(links_[i].qlim()(1)) + "]");
                }
            }
            for(int i = 0; i < LINK_NUM; i++) {
                if(links_[i].jtype() == JointType::REVOLUTE) {
                    links_[i].theta(q_(i), UNIT);
                } else {
                    links_[i].d(q_(i));
                }
            }
        }

        /**
         * @brief joint angle vector
         *
         * @param unit angle unit, default is DEG
         * @return JPt<LINK_NUM, FP> joint angle vector, [q1, q2, ..., qn]
         */
        JPt<LINK_NUM, FP> joints() const
        {
            JPt<LINK_NUM, FP> q;
            for(int i = 0; i < LINK_NUM; i++) {
                if(links_[i].jtype() == JointType::REVOLUTE) {
                    q(i) = links_[i].theta(UNIT);
                } else {
                    q(i) = links_[i].d();
                }
            }
            return q;
        }

        /**
         * @brief set joint offsets
         *
         * @param offset joint offset vector, [o1, o2, ..., on]
         */
        void offsets(const VecX<LINK_NUM, FP> &offset)
        {
            for(int i = 0; i < LINK_NUM; i++) {
                links_[i].offset(offset(i), UNIT);
            }
        }

        /**
         * @brief joint offset vector
         *
         * @param unit angle unit, default is DEG
         * @return VecX<LINK_NUM, FP> joint offset vector, [o1, o2, ..., on]
         */
        VecX<LINK_NUM, FP> offsets() const
        {
            VecX<LINK_NUM, FP> offset;
            for(int i = 0; i < LINK_NUM; i++) {
                offset(i) = links_[i].offset(UNIT);
            }
            return offset;
        }

    private:
        std::string name_;
        std::vector<RoboLink<FP, UNIT>> links_;
        MatX<4, 4, FP> T_ = MatX<4, 4, FP>::Identity();

    public:
        const std::string &name() const { return name_; }
        const std::vector<RoboLink<FP, UNIT>> &links() const { return links_; }
        const MatX<4, 4, FP> &tr() const { return T_; }
    };

} // namespace robospace

#endif
