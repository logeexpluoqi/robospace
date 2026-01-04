/**
 * Author: luoqi
 * Created Date: 2025-12-05 00:43:23
 * Last Modified: 2026-01-04 10:34:19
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
     * @brief Calculate the modulus of a number
     *
     * @param x Number
     * @param y Modulus
     * @return T Modulus of x
     */
    template<typename T = double>
    constexpr auto fmod(const T x, const T y) -> T
    {
        return std::fmod(x, y);
    }

    /**
     * @brief Check if a number is in a range
     *
     * @param x Number
     * @param lim Range limit vector, [min, max]
     * @return true If x is in range
     * @return false If x is not in range
     */
    template<typename T = double>
    bool in_range(const T x,  const VecX<2, T> &lim)
    {
        return (x >= lim(0)) && (x <= lim(1));
    }

    /**
     * @brief Clip a number to a range
     *
     * @param x Number
     * @param lim Range limit vector, [min, max]
     * @return T Clipped number
     */
    template<typename T = double>
    T clip(const T x, const VecX<2, T> &lim)
    {
        return std::max(lim(0), std::min(lim(1), x));
    }
    
    /**
     * @brief Convert a quaternion to a euler angle vector
     *
     * @tparam T Number type
     * @param UNIT Angle unit, default is DEG
     * @param q Quaternion
     * @param order Euler angle order, default is "ZYX"
     * @return VecX<3, T> Euler angle vector, [rx, ry, rz]
     */
    template<typename T = double, AngleUnit UNIT = AngleUnit::DEG>
    VecX<4, T> quat2eul(const VecX<4, T> &q, const std::string &order = "ZYX")
    {
        MatX<3, 3, T> R = q.toRotationMatrix();
        VecX<3, T> eul = rot2eul(R, order);
        if(UNIT == AngleUnit::DEG) {
            eul = rad2deg<3, T>(eul);
        }
        return eul;
    }

    /**
     * @brief Convert a euler angle vector to a quaternion
     *
     * @tparam T Number type
     * @tparam UNIT Angle unit, default is DEG
     * @param eul Euler angle vector, [rx, ry, rz]
     * @param order Euler angle order, default is "ZYX"
     * @return VecX<4, T> Quaternion
     */
    template<typename T = double, AngleUnit UNIT = AngleUnit::DEG>
    MatX<3, 3, T> eul2quat(const VecX<3, T> &eul, const std::string &order = "ZYX")
    {
        VecX<3, T> eul_ = eul;
        if(UNIT == AngleUnit::DEG) {
            eul_ = deg2rad<3, T>(eul);
        }
        MatX<3, 3, T> R = eul2rot(eul_, order);
        return R.toRotationQuaternion();
    }

    /**
     * @brief Convert a quaternion to a rotation matrix
     *
     * @tparam T Number type
     * @param q Quaternion
     * @return MatX<3, 3, T> Rotation matrix
     */
    template<typename T = double>
    MatX<3, 3, T> quat2rot(const VecX<4, T> &q)
    {
        return q.toRotationMatrix();
    }

    /**
     * @brief Convert a rotation matrix to a quaternion
     *
     * @tparam T Number type
     * @param R Rotation matrix
     * @return VecX<4, T> Quaternion
     */
    template<typename T = double>
    VecX<4, T> rot2quat(const MatX<3, 3, T> &R)
    {
        return R.toRotationQuaternion();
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
        if((order == "ZYX") || (order == "zyx")) {
            eul = R.canonicalEulerAngles(2, 1, 0); // Z-Y-X
        } else if((order == "XYZ") || (order == "xyz")) {
            eul = R.canonicalEulerAngles(0, 1, 2); // Z-Y-X
        } else if((order == "YXZ") || (order == "yxz")) {
            eul = R.canonicalEulerAngles(1, 2, 0); // Y-Z-X
        } else if((order == "YZX") || (order == "yzx")) {
            eul = R.canonicalEulerAngles(1, 0, 2); // Y-X-Z
        } else if((order == "XZY") || (order == "xzy")) {
            eul = R.canonicalEulerAngles(0, 2, 1); // X-Z-Y
        } else if((order == "ZXY") || (order == "zxy")) {
            eul = R.canonicalEulerAngles(2, 0, 1); // Z-X-Y
        } else if((order == "ZYZ") || (order == "zyz")) {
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
        if((order == "ZYX") || (order == "zyx")) {
            R =
                Eigen::AngleAxis(eul_(2), VecX<3, T>::UnitZ()) *
                Eigen::AngleAxis(eul_(1), VecX<3, T>::UnitY()) *
                Eigen::AngleAxis(eul_(0), VecX<3, T>::UnitX()).toRotationMatrix();
        } else if((order == "XYZ") || (order == "xyz")) {
            R =
                Eigen::AngleAxis(eul_(0), VecX<3, T>::UnitX()) *
                Eigen::AngleAxis(eul_(1), VecX<3, T>::UnitY()) *
                Eigen::AngleAxis(eul_(2), VecX<3, T>::UnitZ()).toRotationMatrix();
        } else if((order == "YXZ") || (order == "yxz")) {
            R =
                Eigen::AngleAxis(eul_(1), VecX<3, T>::UnitY()) *
                Eigen::AngleAxis(eul_(2), VecX<3, T>::UnitZ()) *
                Eigen::AngleAxis(eul_(0), VecX<3, T>::UnitX()).toRotationMatrix();
        } else if((order == "YZX") || (order == "yzx")) {
            R =
                Eigen::AngleAxis(eul_(1), VecX<3, T>::UnitY()) *
                Eigen::AngleAxis(eul_(2), VecX<3, T>::UnitX()) *
                Eigen::AngleAxis(eul_(0), VecX<3, T>::UnitZ()).toRotationMatrix();
        } else if((order == "XZY") || (order == "xzy")) {
            R =
                Eigen::AngleAxis(eul_(0), VecX<3, T>::UnitX()) *
                Eigen::AngleAxis(eul_(2), VecX<3, T>::UnitZ()) *
                Eigen::AngleAxis(eul_(1), VecX<3, T>::UnitY()).toRotationMatrix();
        } else if((order == "ZXY") || (order == "zxy")) {
            R =
                Eigen::AngleAxis(eul_(2), VecX<3, T>::UnitZ()) *
                Eigen::AngleAxis(eul_(0), VecX<3, T>::UnitX()) *
                Eigen::AngleAxis(eul_(1), VecX<3, T>::UnitY()).toRotationMatrix();
        } else if((order == "ZYZ") || (order == "zyz")) {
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
        if((order == "ZYX") || (order == "zyx")) {
            p.template block<3, 1>(3, 0) = VecX<3, T>{ p(5), p(4), p(3) };
        } else if((order == "XYZ") || (order == "xyz")) {
            p.template block<3, 1>(3, 0) = VecX<3, T>{ p(3), p(4), p(5) };
        } else if((order == "YXZ") || (order == "yxz")) {
            p.template block<3, 1>(3, 0) = VecX<3, T>{ p(4), p(3), p(5) };
        } else if((order == "YZX") || (order == "yzx")) {
            p.template block<3, 1>(3, 0) = VecX<3, T>{ p(5), p(3), p(4) };
        } else if((order == "XZY") || (order == "xzy")) {
            p.template block<3, 1>(3, 0) = VecX<3, T>{ p(3), p(5), p(4) };
        } else if((order == "ZXY") || (order == "zxy")) {
            p.template block<3, 1>(3, 0) = VecX<3, T>{ p(4), p(5), p(3) };
        } else if((order == "ZYZ") || (order == "zyz")) {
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

    /**
     * @brief Rank of a matrix
     *
     * @param mat Matrix
     * @return int Rank of mat
     */
    template<typename Derived>
    int rank(const Eigen::MatrixBase<Derived> &mat)
    {
        return Eigen::FullPivLU<Derived>(mat).rank();
    }

    /**
     * @brief Pseudo-inverse of a matrix, using Moore-Penrose inverse
     *
     * @param mat Matrix
     * @param eps T Small value to consider a singular value as zero
     * @return MatX<Derived::ColsAtCompileTime, Derived::RowsAtCompileTime, T> Pseudo-inverse of mat
     */
    template<typename T = double, typename Derived>
    auto pinv(const Eigen::MatrixBase<Derived> &mat, T eps = std::numeric_limits<T>::epsilon()) -> MatX<Derived::ColsAtCompileTime, Derived::RowsAtCompileTime, T>
    {
        constexpr int cols = Derived::ColsAtCompileTime;
        constexpr int rows = Derived::RowsAtCompileTime;
        using PinvType = Eigen::Matrix<T, cols, rows>;

        Eigen::Matrix<T, Eigen::Dynamic, Eigen::Dynamic> A = mat.template cast<T>();

        Eigen::JacobiSVD<Eigen::Matrix<T, Eigen::Dynamic, Eigen::Dynamic>> svd(
            A, Eigen::ComputeThinU | Eigen::ComputeThinV
        );

        auto singular_val = svd.singularValues();
        auto U = svd.matrixU();
        auto V = svd.matrixV();

        // determine the tolerance to consider a singular value as zero, tol = eps * max(m, n) * max(S)
        T tol = eps * std::max(A.rows(), A.cols()) * singular_val.array().abs().maxCoeff();

        // construct the inverse of singular values S^+
        Eigen::Matrix<T, Eigen::Dynamic, 1> inv_singular(singular_val.size());
        for(int i = 0; i < singular_val.size(); ++i) {
            if(singular_val(i) > tol) {
                inv_singular(i) = T(1) / singular_val(i);
            } else {
                inv_singular(i) = T(0);
            }
        }

        // calculate pseudo-inverse: V * S^+ * U^T
        auto pinvA = V * inv_singular.asDiagonal() * U.transpose();

        return PinvType(pinvA);
    }
} // namespace robospace

#endif
