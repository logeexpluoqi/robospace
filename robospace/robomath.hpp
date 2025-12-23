/**
 * Author: luoqi
 * Created Date: 2025-12-05 00:43:23
 * Last Modified: 2025-12-23 23:07:35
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
    T deg2rad(const T deg)
    {
        return deg * M_PI / 180.0;
    }
    
    /**
     * @brief Convert a degree vector to a radian vector
     *
     * @param deg Degree vector
     * @return VecX<DYNAMIC, T> Radian vector
     */
    template<typename T = double>
    VecX<DYNAMIC, T> deg2rad(const VecX<DYNAMIC, T> &deg)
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
    T rad2deg(T rad)
    {
        return rad * 180.0 / M_PI;
    }

    /**
     * @brief Convert a radian vector to a degree vector
     *
     * @param rad Radian vector
     * @return VecX<DYNAMIC, T> Degree vector
     */
    template<typename T = double>
    VecX<DYNAMIC, T> rad2deg(const VecX<DYNAMIC, T> &rad)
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
            eul = rad2deg(eul);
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
        if(UNIT == AngleUnit::DEG) {
            eul = deg2rad(eul);
        }
        MatX<3, 3, T> R = MatX<3, 3, T>::Identity();
        if(order == "ZYX") {
            R =
                AngleAxis<T>(eul(2), VecX<3, T>::UnitZ()) *
                AngleAxis<T>(eul(1), VecX<3, T>::UnitY()) *
                AngleAxis<T>(eul(0), VecX<3, T>::UnitX()).toRotationMatrix();
        } else if(order == "XYZ") {
            R =
                AngleAxis<T>(eul(0), VecX<3, T>::UnitX()) *
                AngleAxis<T>(eul(1), VecX<3, T>::UnitY()) *
                AngleAxis<T>(eul(2), VecX<3, T>::UnitZ()).toRotationMatrix();
        } else if(order == "YXZ") {
            R =
                AngleAxis<T>(eul(1), VecX<3, T>::UnitY()) *
                AngleAxis<T>(eul(2), VecX<3, T>::UnitZ()) *
                AngleAxis<T>(eul(0), VecX<3, T>::UnitX()).toRotationMatrix();
        } else if(order == "YZX") {
            R =
                AngleAxis<T>(eul(1), VecX<3, T>::UnitY()) *
                AngleAxis<T>(eul(2), VecX<3, T>::UnitX()) *
                AngleAxis<T>(eul(0), VecX<3, T>::UnitZ()).toRotationMatrix();
        } else if(order == "XZY") {
            R =
                AngleAxis<T>(eul(0), VecX<3, T>::UnitX()) *
                AngleAxis<T>(eul(2), VecX<3, T>::UnitZ()) *
                AngleAxis<T>(eul(1), VecX<3, T>::UnitY()).toRotationMatrix();
        } else if(order == "ZXY") {
            R =
                AngleAxis<T>(eul(2), VecX<3, T>::UnitZ()) *
                AngleAxis<T>(eul(0), VecX<3, T>::UnitX()) *
                AngleAxis<T>(eul(1), VecX<3, T>::UnitY()).toRotationMatrix();
        } else if(order == "ZYZ") {
            R =
                AngleAxis<T>(eul(2), VecX<3, T>::UnitZ()) *
                AngleAxis<T>(eul(1), VecX<3, T>::UnitY()) *
                AngleAxis<T>(eul(0), VecX<3, T>::UnitZ()).toRotationMatrix();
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
    VecX<6, T> t2p(const MatX<4, 4, T> &tform, const std::string &order = "ZYX")
    {
        VecX<6, T> p;
        p.template block<3, 1>(0, 0) = tform.template block<3, 1>(0, 3);
        p.template block<3, 1>(3, 0) = rot2eul<T, UNIT>(tform.template block<3, 3>(0, 0), order);
        return p;
    }

    /**
     * @brief Convert a pose vector to a transformation matrix
     *
     * @param p Pose vector, [x, y, z, rx, ry, rz]
     * @return MatX<4, 4, T> Transformation matrix
     */
    template<typename T = double, AngleUnit UNIT = AngleUnit::DEG>
    MatX<4, 4, T> p2t(const VecX<6, T> &p, const std::string &order = "ZYX")
    {
        MatX<4, 4, T> tform;
        tform.template block<3, 3>(0, 0) = eul2rot<T, UNIT>(p.template block<3, 1>(3, 0), order);
        tform.template block<3, 1>(0, 3) = p.template block<3, 1>(0, 0);
        tform(3, 3) = 1.0;
        return tform;
    }

    /**
     * @brief Inverse of a se3 transformation matrix
     *
     * @param tform se3 transformation matrix
     * @return MatX<4, 4, T> Inverse of tform
     */
    template<typename T = double>
    MatX<4, 4, T> se3inv(const MatX<4, 4, T> &tform)
    {
        MatX<4, 4, T> tform_inv;
        tform_inv.template block<3, 3>(0, 0) = tform.template block<3, 3>(0, 0).transpose();
        tform_inv.template block<3, 1>(0, 3) = -tform_inv.template block<3, 3>(0, 0) * tform.template block<3, 1>(0, 3);
        tform_inv(3, 3) = 1.0;
        return tform_inv;
    }

} // namespace robospace

#endif
