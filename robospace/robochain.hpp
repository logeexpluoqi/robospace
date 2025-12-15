/**
 * Author: luoqi
 * Created Date: 2025-11-27 00:39:34
 * Last Modified: 2025-12-16 00:39:45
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
     */
    template <int DOF, int LINK_NUM, typename FP = double>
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
         * @brief se3 transformation matrix
         *
         * @param q joint angle vector, [q1, q2, q3, ..., qn]
         * @return MatX<4, 4, FP> transformation matrix
         */
        MatX<4, 4, FP> se3(const VecX<LINK_NUM, FP> &q)
        {
            for(int i = 0; i < LINK_NUM; i++) {
                if(links_[i].jtype() == JointType::REVOLUTE) {
                    links_[i].theta(q(i));
                } else {
                    links_[i].d(q(i));
                }
            }
            MatX<4, 4, FP> T = MatX<4, 4, FP>::Identity();
            MatX<4, 4, FP> Ti_i1;
            for(auto &link : links_) {
                FP alpha = deg2rad(link.alpha()), a = link.a(), d = link.d(), theta = deg2rad(link.theta());

                if(link.jtype() == JointType::REVOLUTE) {
                    theta = deg2rad(link.theta() + link.offset());
                } else {
                    d = link.d() + link.offset();
                }

                Ti_i1 <<
                    cos(theta), -sin(theta), 0, a,
                    sin(theta) *cos(alpha), cos(theta) *cos(alpha), -sin(alpha), -sin(alpha) * d,
                    sin(theta) *sin(alpha), cos(theta) *sin(alpha), cos(alpha), cos(alpha) *d,
                    0, 0, 0, 1;
                T = T * Ti_i1;
            }
            return T;
        }

        /**
         * @brief se3 transformation matrix
         *
         * @param xyz position vector, [x, y, z]
         * @param rxyz fixed euler angle vector, [rx, ry, rz]
         * @param order euler angle order, default is "ZYX"
         * @return MatX<4, 4, FP> transformation matrix
         */
        MatX<4, 4, FP> se3(const VecX<3, FP> &xyz, const VecX<3, FP> &rxyz, const std::string &order = "ZYX")
        {
            MatX<4, 4, FP> T = MatX<4, 4, FP>::Identity();
            T.template block<3, 3>(0, 0) = eul2rot(rxyz, order);
            T.template block<3, 1>(0, 3) = xyz;
            return T;
        }

        /**
         * @brief se3 transformation matrix
         *
         * @param pose pose vector, [x, y, z, rx, ry, rz]
         * @param order euler angle order, default is "ZYX"
         * @return MatX<4, 4, FP> transformation matrix
         */
        MatX<4, 4, FP> se3(const VecX<6, FP> &pose, const std::string &order = "ZYX")
        {
            return se3(pose.template block<3, 1>(0, 0), pose.template block<3, 1>(3, 0), order);
        }

        /**
         * Forward kinematics
         * @param q joint angle vector, [q1, q2, ..., qn]
         * @param order euler angle order, default is "ZYX"
         * @return CPt<FP> end effector position, [x, y, z, rx, ry, rz]
         * @note The end effector position is in the world frame
         */
        virtual CPt<FP> fk(const VecX<LINK_NUM, FP> &q, const std::string &order = "ZYX")
        {
            T_ = se3(q);
            return t2p(T_, order);
        }

        /**
         * @brief inverse kinematics
         *
         * @param pt end effector position, [x, y, z, rx, ry, rz]
         * @param order euler angle order, default is "ZYX"
         * @return VecX<LINK_NUM, FP> joint angle vector, [q1, q2, ..., qn]
         */
        virtual VecX<LINK_NUM, FP> ik(const CPt<FP> &pt, const std::string &order = "ZYX")
        {
            // Simple numerical IK using Jacobian transpose method
            VecX<LINK_NUM, FP> q = joints();

            return q;
        }

        /**
         * @brief inverse kinematics
         *
         * @param p end effector position, [x, y, z, rx, ry, rz]
         * @param eps tolerance, default is 1e-3
         * @param max_iter maximum iteration number, default is 1000
         * @param order euler angle order, default is "ZYX"
         * @return VecX<LINK_NUM, FP> joint angle vector, [q1, q2, ..., qn]
         */
        virtual VecX<LINK_NUM, FP> ik(const CPt<FP> &pt, FP eps = 1e-3, int max_iter = 1000, const std::string &order = "ZYX")
        {
            VecX<LINK_NUM, FP> q = joints();

            return q;
        }

        /**
         * @brief jacobian matrix
         * @tparam DOF dimension of the jacobian matrix
         * @tparam LINK_NUM link number of the jacobian matrix
         * @tparam FP floating point type
         * @param q joint angle vector, [q1, q2, ..., qn]
         * @return MatX<DOF, LINK_NUM, FP> jacobian matrix
         */
        virtual MatX<DOF, LINK_NUM, FP> jacobian(const VecX<LINK_NUM, FP> &q)
        {
            MatX<DOF, LINK_NUM, FP> jaco = MatX<DOF, LINK_NUM, FP>::Zero();

            // Update links with current joint angles
            for(int i = 0; i < LINK_NUM; i++) {
                if(links_[i].jtype() == JointType::REVOLUTE) {
                    links_[i].theta(q(i));
                } else {
                    links_[i].d(q(i));
                }
            }

            // Initialize transformation matrices
            std::vector<MatX<4, 4, FP>> T_list(LINK_NUM + 1);
            T_list[0] = MatX<4, 4, FP>::Identity();

            // Compute forward transformations
            for(int i = 0; i < LINK_NUM; i++) {
                FP alpha = deg2rad(links_[i].alpha());
                FP a = links_[i].a();
                FP d = links_[i].d();
                FP theta = deg2rad(links_[i].theta());

                FP theta_total = theta;
                FP d_total = d;

                if(links_[i].jtype() == JointType::REVOLUTE) {
                    theta_total = deg2rad(links_[i].theta() + links_[i].offset());
                } else {
                    d_total = links_[i].d() + links_[i].offset();
                }

                MatX<4, 4, FP> Ti;
                Ti <<
                    cos(theta_total), -sin(theta_total), 0, a,
                    sin(theta_total) *cos(alpha), cos(theta_total) *cos(alpha), -sin(alpha), -sin(alpha) * d_total,
                    sin(theta_total) *sin(alpha), cos(theta_total) *sin(alpha), cos(alpha), cos(alpha) *d_total,
                    0, 0, 0, 1;

                T_list[i + 1] = T_list[i] * Ti;
            }

            // End effector position
            VecX<3, FP> pe = T_list[LINK_NUM].template block<3, 1>(0, 3);

            // Compute Jacobian column by column
            for(int i = 0; i < LINK_NUM; i++) {
                // Position vector from joint i+1 to end effector
                VecX<3, FP> p_i = pe - T_list[i].template block<3, 1>(0, 3);

                if(links_[i].jtype() == JointType::REVOLUTE) {
                    // For revolute joint: Jv = z_{i-1} × (pe - p_{i-1}), Jw = z_{i-1}
                    VecX<3, FP> z_axis = T_list[i].template block<3, 1>(0, 2); // z-axis of joint frame

                    // Linear velocity component
                    jaco.template block<3, 1>(0, i) = z_axis.cross(p_i);
                    // Angular velocity component  
                    jaco.template block<3, 1>(3, i) = z_axis;
                } else {
                    // For prismatic joint: Jv = z_{i-1}, Jw = 0
                    VecX<3, FP> z_axis = T_list[i].template block<3, 1>(0, 2);
                    jaco.template block<3, 1>(0, i) = z_axis;
                    jaco.template block<3, 1>(3, i) = VecX<3, FP>::Zero();
                }
            }

            return jaco;
        }

        /**
         * @brief joint angle vector
         *
         * @return JPt<LINK_NUM, FP> joint angle vector, [q1, q2, ..., qn]
         */
        JPt<LINK_NUM, FP> joints() const
        {
            JPt<LINK_NUM, FP> q;
            for(int i = 0; i < LINK_NUM; i++) {
                if(links_[i].jtype() == JointType::REVOLUTE) {
                    q(i) = links_[i].theta();
                } else {
                    q(i) = links_[i].d();
                }
            }
            return q;
        }

        /**
         * @brief joint offset vector
         *
         * @return VecX<LINK_NUM, FP> joint offset vector, [o1, o2, ..., on]
         */
        VecX<LINK_NUM, FP> offsets() const
        {
            VecX<LINK_NUM, FP> offset;
            for(int i = 0; i < LINK_NUM; i++) {
                offset(i) = links_[i].offset();
            }
            return offset;
        }

    private:
        std::string name_;
        std::vector<RoboLink<FP>> links_;
        MatX<4, 4, FP> T_ = MatX<4, 4, FP>::Identity();

    public:
        const std::string &name() const { return name_; }
        const std::vector<RoboLink<FP>> &links() const { return links_; }
        const MatX<4, 4, FP> &se3() const { return T_; }
    };

} // namespace robospace

#endif
