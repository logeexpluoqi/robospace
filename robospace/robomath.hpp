/**
 * Author: luoqi
 * Created Date: 2025-12-05 00:43:23
 * Last Modified: 2025-12-09 17:39:12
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
    T deg2rad(T deg)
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
     * @brief Convert a rotation matrix to a euler angle vector
     *
     * @param R Rotation matrix
     * @return VecX<3, T> Euler angle vector, [rx, ry, rz]
     */
    template<typename T = double>
    VecX<3, T> rot2eul(const MatX<3, 3, T> &R)
    {
        T rx, ry, rz;
        ry = atan2(-R(2, 0), sqrt(R(0, 0) * R(0, 0) + R(1, 0) * R(1, 0)));
        if(ry == M_PI_2) {
            rz = 0;
            rx = atan2(R(0, 1), R(1, 1));
        } else if(ry == -M_PI_2) {
            rz = 0;
            rx = -atan2(R(0, 1), R(1, 1));
        } else {
            rz = atan2(R(1, 0) / cos(ry), R(0, 0) / cos(ry));
            rx = atan2(R(2, 1) / cos(ry), R(2, 2) / cos(ry));
        }
        return rad2deg(VecX<3, T>(rx, ry, rz));
    }

    /**
     * @brief Convert a euler angle vector to a rotation matrix
     *
     * @param eul Euler angle vector, [rx, ry, rz]
     * @return MatX<3, 3, T> Rotation matrix
     */
    template<typename T = double>
    MatX<3, 3, T> eul2rot(const VecX<3, T> &eul)
    {
        eul = rad2deg(eul);
        MatX<3, 3, T> R = AngleAxis<T>(eul(2), VecX<3, T>::UnitZ()) *
            AngleAxis<T>(eul(1), VecX<3, T>::UnitY()) *
            AngleAxis<T>(eul(0), VecX<3, T>::UnitX()).toRotationMatrix();
        return R;
    }

    /**
     * @brief Convert a transformation matrix to a pose vector
     *
     * @param tform Transformation matrix
     * @return VecX<6, T> Pose vector, [x, y, z, rx, ry, rz]
     */
    template<typename T = double>
    VecX<6, T> t2p(const MatX<4, 4, T> &tform)
    {
        VecX<6, T> p;
        p.template block<3, 1>(0, 0) = tform.template block<3, 1>(0, 3);
        p.template block<3, 1>(3, 0) = rot2eul<T>(tform.template block<3, 3>(0, 0));
        return p;
    }

    /**
     * @brief Convert a pose vector to a transformation matrix
     *
     * @param p Pose vector, [x, y, z, rx, ry, rz]
     * @return MatX<4, 4, T> Transformation matrix
     */
    template<typename T = double>
    MatX<4, 4, T> p2t(const VecX<6, T> &p)
    {
        MatX<4, 4, T> tform;
        tform.template block<3, 3>(0, 0) = eul2rot<T>(p.template block<3, 1>(3, 0));
        tform.template block<3, 1>(0, 3) = p.template block<3, 1>(0, 0);
        tform(3, 3) = 1.0;
        return tform;
    }

} // namespace robospace

#endif
