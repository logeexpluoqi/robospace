/**
 * Author: luoqi
 * Created Date: 2025-11-27 00:39:34
 * Last Modified: 2025-12-23 23:11:0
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
    template <int DOF, int LINK_NUM, typename FP = double, AngleUnit UNIT = AngleUnit::DEG>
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
                    links_[i].theta(q(i), UNIT);
                } else {
                    links_[i].d(q(i));
                }
            }
            MatX<4, 4, FP> T = MatX<4, 4, FP>::Identity();
            MatX<4, 4, FP> Ti_i1;
            for(auto &link : links_) {
                FP alpha = link.alpha(AngleUnit::RAD), a = link.a(), d = link.d(), theta = link.theta(AngleUnit::RAD);

                if(link.jtype() == JointType::REVOLUTE) {
                    theta += link.offset(AngleUnit::RAD);
                } else {
                    d += link.offset();
                }

                FP st = sin(theta), ct = cos(theta);
                FP sa = sin(alpha), ca = cos(alpha);

                Ti_i1 <<
                    ct, -st, 0, a,
                    st *ca, ct *ca, -sa, -sa * d,
                    st *sa, ct *sa, ca, ca *d,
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
         * @param q joint angle or position vector, [q1, q2, ..., qn]
         * @return MatX<DOF, LINK_NUM, FP> jacobian matrix
         */
        virtual MatX<DOF, LINK_NUM, FP> jacobian(const VecX<LINK_NUM, FP> &q)
        {
            MatX<DOF, LINK_NUM, FP> jacob = MatX<DOF, LINK_NUM, FP>::Zero();

            // Update links with current joint angles
            for(int i = 0; i < LINK_NUM; i++) {
                if(links_[i].jtype() == JointType::REVOLUTE) {
                    links_[i].theta(q(i), UNIT);
                } else {
                    links_[i].d(q(i));
                }
            }

            // Initialize transformation matrices
            MatX<4, 4, FP> T0_i[LINK_NUM + 1];
            T0_i[0] = MatX<4, 4, FP>::Identity();

            // Compute forward transformations
            for(int i = 0; i < LINK_NUM; i++) {
                FP alpha = links_[i].alpha(AngleUnit::RAD);
                FP a = links_[i].a();
                FP d = links_[i].d();
                FP theta = links_[i].theta(AngleUnit::RAD);

                if(links_[i].jtype() == JointType::REVOLUTE) {
                    theta += links_[i].offset(AngleUnit::RAD);
                } else {
                    d += links_[i].offset();
                }

                FP st = sin(theta), ct = cos(theta);
                FP sa = sin(alpha), ca = cos(alpha);

                MatX<4, 4, FP> Ti;
                Ti << ct, -st, 0, a,
                    st *ca, ct *ca, -sa, -sa * d,
                    st *sa, ct *sa, ca, ca *d,
                    0, 0, 0, 1;

                T0_i[i + 1] = T0_i[i] * Ti;
            }

            // End effector position
            VecX<3, FP> pe = T0_i[LINK_NUM].template block<3, 1>(0, 3);

            // Compute Jacobian
            for(int i = 0; i < LINK_NUM; i++) {
                FP alpha = links_[i].alpha(AngleUnit::RAD);
                // Rotation matrix for each link
                MatX<4, 4, FP> rotx_alpha;
                rotx_alpha << 1, 0, 0, 0,
                    0, cos(alpha), -sin(alpha), 0,
                    0, sin(alpha), cos(alpha), 0,
                    0, 0, 0, 1;

                // Modified transformation matrix
                MatX<4, 4, FP> T_md = T0_i[i] * rotx_alpha;
                VecX<3, FP> p_i = T0_i[i].template block<3, 1>(0, 3);
                VecX<3, FP> zi = T_md.template block<3, 1>(0, 2);

                if(links_[i].jtype() == JointType::REVOLUTE) {
                    jacob.template block<3, 1>(0, i) = zi.cross(pe - p_i);
                    jacob.template block<3, 1>(3, i) = zi;
                } else {
                    jacob.template block<3, 1>(0, i) = zi;
                    jacob.template block<3, 1>(3, i) = VecX<3, FP>::Zero();
                }
            }

            return jacob;
        }

        virtual MatX<DOF, LINK_NUM, FP> jacobfk(const VecX<LINK_NUM, FP> &q)
        {
            MatX<DOF, LINK_NUM, FP> jacob = MatX<DOF, LINK_NUM, FP>::Zero();
            // Update links with current joint angles
            for(int i = 0; i < LINK_NUM; i++) {
                if(links_[i].jtype() == JointType::REVOLUTE) {
                    links_[i].theta(q(i), UNIT);
                } else {
                    links_[i].d(q(i));
                }
            }

            // Initialize transformation matrices
            MatX<4, 4, FP> T0_i[LINK_NUM + 1];
            T0_i[0] = MatX<4, 4, FP>::Identity();

            // Compute forward transformations
            for(int i = 0; i < LINK_NUM; i++) {
                FP alpha = links_[i].alpha(AngleUnit::RAD);
                FP a = links_[i].a();
                FP d = links_[i].d();
                FP theta = links_[i].theta(AngleUnit::RAD);

                if(links_[i].jtype() == JointType::REVOLUTE) {
                    theta += links_[i].offset(AngleUnit::RAD);
                } else {
                    d += links_[i].offset();
                }

                FP st = sin(theta), ct = cos(theta);
                FP sa = sin(alpha), ca = cos(alpha);

                MatX<4, 4, FP> Ti;
                Ti << ct, -st, 0, a,
                    st *ca, ct *ca, -sa, -sa * d,
                    st *sa, ct *sa, ca, ca *d,
                    0, 0, 0, 1;

                T0_i[i + 1] = T0_i[i] * Ti;
            }

            // End effector position
            VecX<3, FP> pe = T0_i[LINK_NUM].template block<3, 1>(0, 3);

            // Compute Jacobian
            for(int i = 0; i < LINK_NUM; i++) {
                FP alpha = links_[i].alpha(AngleUnit::RAD);
                // Rotation matrix for each link
                MatX<4, 4, FP> rotx_alpha;
                rotx_alpha << 1, 0, 0, 0,
                    0, cos(alpha), -sin(alpha), 0,
                    0, sin(alpha), cos(alpha), 0,
                    0, 0, 0, 1;

                // Modified transformation matrix
                MatX<4, 4, FP> T_md = T0_i[i] * rotx_alpha;
                VecX<3, FP> p_i = T0_i[i].template block<3, 1>(0, 3);
                VecX<3, FP> zi = T_md.template block<3, 1>(0, 2);

                if(links_[i].jtype() == JointType::REVOLUTE) {
                    jacob.template block<3, 1>(0, i) = zi.cross(pe - p_i);
                    jacob.template block<3, 1>(3, i) = zi;
                } else {
                    jacob.template block<3, 1>(0, i) = zi;
                    jacob.template block<3, 1>(3, i) = VecX<3, FP>::Zero();
                }
            }
            T_ = T0_i[LINK_NUM];

            return jacob;
        }

        /**
         * @brief set joint angles
         *
         * @param q joint angle vector, [q1, q2, ..., qn]
         */
        void joints(const VecX<LINK_NUM, FP> &q)
        {
            for(int i = 0; i < LINK_NUM; i++) {
                if(links_[i].jtype() == JointType::REVOLUTE) {
                    links_[i].theta(q(i), UNIT);
                } else {
                    links_[i].d(q(i));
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
        const MatX<4, 4, FP> &se3() const { return T_; }
    };

} // namespace robospace

#endif
