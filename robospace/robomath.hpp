/**
 * Author: luoqi
 * Created Date: 2025-12-05 00:43:23
 * Last Modified: 2025-12-31 14:24:15
 * Modified By: luoqi at <**@****>
 * Copyright (c) 2025 <*****>
 * Description:
 */

#ifndef _ROBOMATH_HPP_
#define _ROBOMATH_HPP_

#include <Eigen/Dense>
#include "robotype.h"

namespace robospace {

    /**
     * @brief Convert a degree to a radian
     *
     * @param deg Degree
     * @return T Radian
     */
    template<typename T = double>
    constexpr auto deg2rad(const T deg) -> T
    {
        return deg * M_PI / 180.0;
    }

    /**
     * @brief Convert a degree vector to a radian vector
     *
     * @param deg Degree vector
     * @return VecX<DYNAMIC, T> Radian vector
     */
    template<int N = DYNAMIC, typename T = double>
    constexpr auto deg2rad(const VecX<N, T> &deg) -> VecX<N, T>
    {
        return deg * M_PI / 180.0;
    }

    /**
     * @brief Convert a radian to a degree
     *
     * @param rad Radian
     * @return T Degree
     */
    template<typename T = double>
    constexpr auto rad2deg(T rad) -> T
    {
        return rad * 180.0 / M_PI;
    }

    /**
     * @brief Convert a radian vector to a degree vector
     *
     * @param rad Radian vector
     * @return VecX<DYNAMIC, T> Degree vector
     */
    template<int N = DYNAMIC, typename T = double>
    constexpr auto rad2deg(const VecX<N, T> &rad) -> VecX<N, T>
    {
        return rad * 180.0 / M_PI;
    }

    /**
     * @brief Convert a rotation matrix to a euler angle vector
     *
     * @param R Rotation matrix
     * @param order Euler angle order, default is "ZYX"
     * @return VecX<3, T> Euler angle vector, [rx, ry, rz]
     */
    template<typename T = double, AngleUnit UNIT = AngleUnit::DEG>
    VecX<3, T> rot2eul(const MatX<3, 3, T> &R, const std::string &order = "ZYX")
    {
        VecX<3, T> eul;
        if(order == "ZYX") {
            eul = R.canonicalEulerAngles(2, 1, 0); // Z-Y-X
        } else if(order == "XYZ") {
            eul = R.canonicalEulerAngles(0, 1, 2); // Z-Y-X
        } else if(order == "YXZ") {
            eul = R.canonicalEulerAngles(1, 2, 0); // Y-Z-X
        } else if(order == "YZX") {
            eul = R.canonicalEulerAngles(1, 0, 2); // Y-X-Z
        } else if(order == "XZY") {
            eul = R.canonicalEulerAngles(0, 2, 1); // X-Z-Y
        } else if(order == "ZXY") {
            eul = R.canonicalEulerAngles(2, 0, 1); // Z-X-Y
        } else if(order == "ZYZ") {
            eul = R.canonicalEulerAngles(2, 1, 2); // Z-Y-Z
        } else {
            throw std::runtime_error("Invalid euler angle order");
        }
        if(UNIT == AngleUnit::DEG) {
            eul = rad2deg<3, T>(eul);
        }
        return eul;
    }

    /**
     * @brief Convert a euler angle vector to a rotation matrix
     *
     * @param eul Euler angle vector, [rx, ry, rz]
     * @param order Euler angle order, default is "ZYX"
     * @return MatX<3, 3, T> Rotation matrix
     */
    template<typename T = double, AngleUnit UNIT = AngleUnit::DEG>
    MatX<3, 3, T> eul2rot(const VecX<3, T> &eul, const std::string &order = "ZYX")
    {
        auto eul_ = eul;
        if(UNIT == AngleUnit::DEG) {
            eul_ = deg2rad<3, T>(eul);
        }
        MatX<3, 3, T> R = MatX<3, 3, T>::Identity();
        if(order == "ZYX") {
            R =
                Eigen::AngleAxis(eul_(2), VecX<3, T>::UnitZ()) *
                Eigen::AngleAxis(eul_(1), VecX<3, T>::UnitY()) *
                Eigen::AngleAxis(eul_(0), VecX<3, T>::UnitX()).toRotationMatrix();
        } else if(order == "XYZ") {
            R =
                Eigen::AngleAxis(eul_(0), VecX<3, T>::UnitX()) *
                Eigen::AngleAxis(eul_(1), VecX<3, T>::UnitY()) *
                Eigen::AngleAxis(eul_(2), VecX<3, T>::UnitZ()).toRotationMatrix();
        } else if(order == "YXZ") {
            R =
                Eigen::AngleAxis(eul_(1), VecX<3, T>::UnitY()) *
                Eigen::AngleAxis(eul_(2), VecX<3, T>::UnitZ()) *
                Eigen::AngleAxis(eul_(0), VecX<3, T>::UnitX()).toRotationMatrix();
        } else if(order == "YZX") {
            R =
                Eigen::AngleAxis(eul_(1), VecX<3, T>::UnitY()) *
                Eigen::AngleAxis(eul_(2), VecX<3, T>::UnitX()) *
                Eigen::AngleAxis(eul_(0), VecX<3, T>::UnitZ()).toRotationMatrix();
        } else if(order == "XZY") {
            R =
                Eigen::AngleAxis(eul_(0), VecX<3, T>::UnitX()) *
                Eigen::AngleAxis(eul_(2), VecX<3, T>::UnitZ()) *
                Eigen::AngleAxis(eul_(1), VecX<3, T>::UnitY()).toRotationMatrix();
        } else if(order == "ZXY") {
            R =
                Eigen::AngleAxis(eul_(2), VecX<3, T>::UnitZ()) *
                Eigen::AngleAxis(eul_(0), VecX<3, T>::UnitX()) *
                Eigen::AngleAxis(eul_(1), VecX<3, T>::UnitY()).toRotationMatrix();
        } else if(order == "ZYZ") {
            R =
                Eigen::AngleAxis(eul_(2), VecX<3, T>::UnitZ()) *
                Eigen::AngleAxis(eul_(1), VecX<3, T>::UnitY()) *
                Eigen::AngleAxis(eul_(0), VecX<3, T>::UnitZ()).toRotationMatrix();
        } else {
            throw std::runtime_error("Invalid euler angle order");
        }
        return R;
    }

    /**
     * @brief Convert a transformation matrix to a pose vector
     *
     * @param tform Transformation matrix
     * @param order Euler angle order, default is "ZYX"
     * @return VecX<6, T> Pose vector, [x, y, z, rx, ry, rz]
     */
    template<typename T = double, AngleUnit UNIT = AngleUnit::DEG>
    VecX<6, T> tform2trvec(const MatX<4, 4, T> &tform, const std::string &order = "ZYX")
    {
        VecX<6, T> p;
        p.template block<3, 1>(0, 0) = tform.template block<3, 1>(0, 3);
        p.template block<3, 1>(3, 0) = rot2eul<T, UNIT>(tform.template block<3, 3>(0, 0), order);
        if(order == "ZYX") {
            p.template block<3, 1>(3, 0) = VecX<3, T>{ p(5), p(4), p(3) };
        } else if(order == "XYZ") {
            p.template block<3, 1>(3, 0) = VecX<3, T>{ p(3), p(4), p(5) };
        } else if(order == "YXZ") {
            p.template block<3, 1>(3, 0) = VecX<3, T>{ p(4), p(3), p(5) };
        } else if(order == "YZX") {
            p.template block<3, 1>(3, 0) = VecX<3, T>{ p(5), p(3), p(4) };
        } else if(order == "XZY") {
            p.template block<3, 1>(3, 0) = VecX<3, T>{ p(3), p(5), p(4) };
        } else if(order == "ZXY") {
            p.template block<3, 1>(3, 0) = VecX<3, T>{ p(4), p(5), p(3) };
        } else if(order == "ZYZ") {
            p.template block<3, 1>(3, 0) = VecX<3, T>{ p(5), p(4), p(3) };
        } else {
            throw std::runtime_error("Invalid euler angle order");
        }
        
        return p;
    }

    /**
     * @brief Convert a pose vector to a transformation matrix
     *
     * @param p Pose vector, [x, y, z, rx, ry, rz]
     * @return MatX<4, 4, T> Transformation matrix
     */
    template<typename T = double, AngleUnit UNIT = AngleUnit::DEG>
    MatX<4, 4, T> trvec2tform(const VecX<6, T> &p, const std::string &order = "ZYX")
    {
        MatX<4, 4, T> tform = MatX<4, 4, T>::Identity();
        tform.template block<3, 3>(0, 0) = eul2rot<T, UNIT>(p.template block<3, 1>(3, 0), order);
        tform.template block<3, 1>(0, 3) = p.template block<3, 1>(0, 0);
        return tform;
    }

    /**
     * @brief Inverse of a tform transformation matrix
     *
     * @param tform tform transformation matrix
     * @return MatX<4, 4, T> Inverse of tform
     */
    template<typename T = double>
    MatX<4, 4, T> itform(const MatX<4, 4, T> &tform)
    {
        MatX<4, 4, T> inv = MatX<4, 4, T>::Identity();
        inv.template block<3, 3>(0, 0) = tform.template block<3, 3>(0, 0).transpose();
        inv.template block<3, 1>(0, 3) = -inv.template block<3, 3>(0, 0) * tform.template block<3, 1>(0, 3);
        return inv;
    }

    template<typename Derived>
    int rank(const Eigen::MatrixBase<Derived> &mat)
    {
        return Eigen::FullPivLU<Derived>(mat).rank();
    }
} // namespace robospace

#endif
