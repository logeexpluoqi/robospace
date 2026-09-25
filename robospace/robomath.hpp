/**
 * Author: luoqi
 * Created Date: 2025-12-05 00:43:23
 * Last Modified: 2026-09-24 00:00:00
 * Modified By: luoqi at <**@****>
 * Copyright (c) 2025 <*****>
 * Description: Basic robotics math utilities: angle/unit conversion, conversion
 *              among attitude representations, matrix rank and pseudo-inverse.
 */

#ifndef _ROBOMATH_HPP_
#define _ROBOMATH_HPP_

#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include "robotype.h"

namespace robospace {

    /**
     * @brief Pi constant
     *
     * Defined in-library instead of using M_PI to avoid depending on POSIX macros
     */
    template<typename T = double>
    constexpr T kPi = T(3.141592653589793238462643383279502884L);

    namespace detail {
        /**
         * @brief Parse an euler order string into the three rotation axis indices
         *        in {0=x, 1=y, 2=z}
         *
         * @param order rotation order, one of XYZ/YXZ/YZX/XZY/ZXY/ZYX (case insensitive)
         * @param axis output, axis[k] is the k-th applied rotation axis
         * @throw std::invalid_argument if the order string is invalid
         */
        inline void euler_order_axes(const std::string &order, int axis[3])
        {
            std::string key = order;
            for(auto &c : key) {
                c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
            }
            if(key == "ZYX") {
                axis[0] = 2; axis[1] = 1; axis[2] = 0;
            } else if(key == "XYZ") {
                axis[0] = 0; axis[1] = 1; axis[2] = 2;
            } else if(key == "YXZ") {
                axis[0] = 1; axis[1] = 0; axis[2] = 2;
            } else if(key == "YZX") {
                axis[0] = 1; axis[1] = 2; axis[2] = 0;
            } else if(key == "XZY") {
                axis[0] = 0; axis[1] = 2; axis[2] = 1;
            } else if(key == "ZXY") {
                axis[0] = 2; axis[1] = 0; axis[2] = 1;
            } else {
                throw std::invalid_argument("Invalid euler angle order: " + order);
            }
        }
    } // namespace detail

    /**
     * @brief Convert degrees to radians
     *
     * @param deg angle in degrees
     * @return T angle in radians
     */
    template<typename T = double>
    constexpr auto deg2rad(const T deg) -> T
    {
        return deg * kPi<T> / T(180);
    }

    /**
     * @brief Convert a degree vector to a radian vector
     *
     * @param deg vector in degrees
     * @return VecX<N, T> vector in radians
     */
    template<int N = DYNAMIC, typename T = double>
    auto deg2rad(const VecX<N, T> &deg) -> VecX<N, T>
    {
        return deg * (kPi<T> / T(180));
    }

    /**
     * @brief Convert radians to degrees
     *
     * @param rad angle in radians
     * @return T angle in degrees
     */
    template<typename T = double>
    constexpr auto rad2deg(const T rad) -> T
    {
        return rad * T(180) / kPi<T>;
    }

    /**
     * @brief Convert a radian vector to a degree vector
     *
     * @param rad vector in radians
     * @return VecX<N, T> vector in degrees
     */
    template<int N = DYNAMIC, typename T = double>
    auto rad2deg(const VecX<N, T> &rad) -> VecX<N, T>
    {
        return rad * (T(180) / kPi<T>);
    }

    /**
     * @brief Floating point modulo, the result takes the sign of x
     *
     * @param x dividend
     * @param y divisor
     * @return T x modulo y
     */
    template<typename T = double>
    auto fmod(const T x, const T y) -> T
    {
        return std::fmod(x, y);
    }

    /**
     * @brief Check whether a value lies inside a closed interval
     *
     * @param x value
     * @param lim lower and upper bounds, [min, max]
     * @return true if inside the interval
     * @return false otherwise
     */
    template<typename T = double>
    bool in_range(const T x, const VecX<2, T> &lim)
    {
        return (x >= lim(0)) && (x <= lim(1));
    }

    /**
     * @brief Clamp a value into a closed interval
     *
     * @param x value
     * @param lim lower and upper bounds, [min, max]
     * @return T clamped value
     */
    template<typename T = double>
    T clip(const T x, const VecX<2, T> &lim)
    {
        return std::max(lim(0), std::min(lim(1), x));
    }

    /**
     * @brief Convert euler angles to a rotation matrix
     *
     * Library-wide convention: the input vector is always [rx, ry, rz], i.e. each
     * component corresponds to a fixed axis regardless of the order; `order` only
     * defines the sequence of the three elementary rotations:
     *     R = A(order[0], e(order[0])) * A(order[1], e(order[1])) * A(order[2], e(order[2]))
     * for example order = "ZYX" gives R = Rz(rz) * Ry(ry) * Rx(rx).
     *
     * @tparam T scalar type
     * @tparam UNIT unit of the input angles, DEG by default
     * @param eul euler angles, [rx, ry, rz]
     * @param order rotation order, "ZYX" by default
     * @return MatX<3, 3, T> rotation matrix
     * @throw std::invalid_argument if the order is invalid
     */
    template<typename T = double, AngleUnit UNIT = AngleUnit::DEG>
    MatX<3, 3, T> eul2rot(const VecX<3, T> &eul, const std::string &order = "ZYX")
    {
        int axis[3];
        detail::euler_order_axes(order, axis);

        VecX<3, T> e = eul;
        if(UNIT == AngleUnit::DEG) {
            e = deg2rad<3, T>(eul);
        }

        MatX<3, 3, T> R = MatX<3, 3, T>::Identity();
        for(int k = 0; k < 3; k++) {
            VecX<3, T> unit_axis = VecX<3, T>::Zero();
            unit_axis(axis[k]) = T(1);
            R = R * Eigen::AngleAxis<T>(e(axis[k]), unit_axis).toRotationMatrix();
        }
        return R;
    }

    /**
     * @brief Convert a rotation matrix to euler angles
     *
     * Exactly inverse to eul2rot: the result is always [rx, ry, rz] and `order` only
     * selects the decomposition sequence. The solution is unique away from singular
     * poses; at gimbal lock (middle angle = +-90 deg) there are infinitely many
     * solutions and the canonical one returned here keeps |middle angle| <= 90 deg.
     *
     * @tparam T scalar type
     * @tparam UNIT unit of the output angles, DEG by default
     * @param R rotation matrix
     * @param order rotation order, "ZYX" by default
     * @return VecX<3, T> euler angles, [rx, ry, rz]
     * @throw std::invalid_argument if the order is invalid
     */
    template<typename T = double, AngleUnit UNIT = AngleUnit::DEG>
    VecX<3, T> rot2eul(const MatX<3, 3, T> &R, const std::string &order = "ZYX")
    {
        int axis[3];
        detail::euler_order_axes(order, axis);

        // canonicalEulerAngles(a0, a1, a2) satisfies R = A(a0, r0) * A(a1, r1) * A(a2, r2),
        // so r(k) is the angle about axis[k] and must be scattered back into [rx, ry, rz]
        VecX<3, T> r = R.template cast<T>().canonicalEulerAngles(axis[0], axis[1], axis[2]);

        VecX<3, T> eul;
        for(int k = 0; k < 3; k++) {
            eul(axis[k]) = r(k);
        }
        if(UNIT == AngleUnit::DEG) {
            eul = rad2deg<3, T>(eul);
        }
        return eul;
    }

    /**
     * @brief Convert a homogeneous transform to a pose vector
     *
     * @tparam T scalar type
     * @tparam UNIT unit of the attitude angles, DEG by default
     * @param tform homogeneous transform matrix
     * @param order euler rotation order, "ZYX" by default
     * @return VecX<6, T> pose vector, [x, y, z, rx, ry, rz]
     * @throw std::invalid_argument if the order is invalid
     */
    template<typename T = double, AngleUnit UNIT = AngleUnit::DEG>
    VecX<6, T> tform2trvec(const MatX<4, 4, T> &tform, const std::string &order = "ZYX")
    {
        VecX<6, T> p;
        p.template head<3>() = tform.template block<3, 1>(0, 3);
        p.template tail<3>() = rot2eul<T, UNIT>(tform.template block<3, 3>(0, 0), order);
        return p;
    }

    /**
     * @brief Convert a pose vector to a homogeneous transform
     *
     * Exactly inverse to tform2trvec.
     *
     * @tparam T scalar type
     * @tparam UNIT unit of the attitude angles, DEG by default
     * @param p pose vector, [x, y, z, rx, ry, rz]
     * @param order euler rotation order, "ZYX" by default
     * @return MatX<4, 4, T> homogeneous transform matrix
     * @throw std::invalid_argument if the order is invalid
     */
    template<typename T = double, AngleUnit UNIT = AngleUnit::DEG>
    MatX<4, 4, T> trvec2tform(const VecX<6, T> &p, const std::string &order = "ZYX")
    {
        MatX<4, 4, T> tform = MatX<4, 4, T>::Identity();
        tform.template block<3, 3>(0, 0) = eul2rot<T, UNIT>(p.template tail<3>(), order);
        tform.template block<3, 1>(0, 3) = p.template head<3>();
        return tform;
    }

    /**
     * @brief Convert a quaternion to a rotation matrix
     *
     * @tparam T scalar type
     * @param q quaternion, normalised internally
     * @return MatX<3, 3, T> rotation matrix
     */
    template<typename T = double>
    MatX<3, 3, T> quat2rot(const Eigen::Quaternion<T> &q)
    {
        return q.normalized().toRotationMatrix();
    }

    /**
     * @brief Convert a rotation matrix to a quaternion
     *
     * @tparam T scalar type
     * @param R rotation matrix, must be orthonormal with determinant +1
     * @return Eigen::Quaternion<T> unit quaternion
     */
    template<typename T = double>
    Eigen::Quaternion<T> rot2quat(const MatX<3, 3, T> &R)
    {
        Eigen::Quaternion<T> q(R);
        return q.normalized();
    }

    /**
     * @brief Convert a quaternion to euler angles
     *
     * @tparam T scalar type
     * @tparam UNIT unit of the output angles, DEG by default
     * @param q quaternion, normalised internally
     * @param order euler rotation order, "ZYX" by default
     * @return VecX<3, T> euler angles, [rx, ry, rz]
     */
    template<typename T = double, AngleUnit UNIT = AngleUnit::DEG>
    VecX<3, T> quat2eul(const Eigen::Quaternion<T> &q, const std::string &order = "ZYX")
    {
        return rot2eul<T, UNIT>(quat2rot<T>(q), order);
    }

    /**
     * @brief Convert euler angles to a quaternion
     *
     * @tparam T scalar type
     * @tparam UNIT unit of the input angles, DEG by default
     * @param eul euler angles, [rx, ry, rz]
     * @param order euler rotation order, "ZYX" by default
     * @return Eigen::Quaternion<T> unit quaternion
     */
    template<typename T = double, AngleUnit UNIT = AngleUnit::DEG>
    Eigen::Quaternion<T> eul2quat(const VecX<3, T> &eul, const std::string &order = "ZYX")
    {
        return Eigen::Quaternion<T>(eul2rot<T, UNIT>(eul, order));
    }

    /**
     * @brief Inverse of a homogeneous transform
     *
     * Exploits the rigid body structure instead of a general matrix inverse:
     *     T = [R t; 0 1]  =>  T^-1 = [R^T, -R^T t; 0 1]
     *
     * @param tform homogeneous transform matrix
     * @return MatX<4, 4, T> inverse transform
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
     * @brief Matrix rank based on full-pivot LU decomposition
     *
     * Accepts any matrix expression (e.g. a matrix product); the input is evaluated
     * into a concrete matrix internally.
     *
     * @param mat input matrix or matrix expression
     * @return int rank of the matrix
     */
    template<typename Derived>
    int rank(const Eigen::MatrixBase<Derived> &mat)
    {
        using PlainType = typename Derived::PlainObject;
        return Eigen::FullPivLU<PlainType>(PlainType(mat)).rank();
    }

    /**
     * @brief Moore-Penrose pseudo-inverse of a matrix based on SVD
     *
     * For A = U S V^T the pseudo-inverse is A^+ = V S^+ U^T, where S^+ inverts the
     * singular values above the tolerance t and zeroes the rest. The tolerance is
     * t = eps * max(m, n) * s_max; for a zero matrix s_max == 0 so t = 0 and the
     * pseudo-inverse is the zero matrix.
     *
     * @tparam T output scalar type
     * @param mat input matrix
     * @param eps relative tolerance factor, machine epsilon by default
     * @return MatX<Derived::ColsAtCompileTime, Derived::RowsAtCompileTime, T> pseudo-inverse
     */
    template<typename T = double, typename Derived>
    auto pinv(const Eigen::MatrixBase<Derived> &mat, T eps = std::numeric_limits<T>::epsilon())
            -> MatX<Derived::ColsAtCompileTime, Derived::RowsAtCompileTime, T>
    {
        constexpr int cols = Derived::ColsAtCompileTime;
        constexpr int rows = Derived::RowsAtCompileTime;
        using PinvType = Eigen::Matrix<T, cols, rows>;

        Eigen::Matrix<T, Eigen::Dynamic, Eigen::Dynamic> A = mat.template cast<T>();
        if(A.size() == 0) {
            return PinvType();
        }

        Eigen::JacobiSVD<Eigen::Matrix<T, Eigen::Dynamic, Eigen::Dynamic>> svd(A, Eigen::ComputeThinU |
                                                                                          Eigen::ComputeThinV);

        const auto singular_val = svd.singularValues();
        const auto U = svd.matrixU();
        const auto V = svd.matrixV();

        // tolerance: tol = eps * max(m, n) * s_max
        const T tol = eps * static_cast<T>(std::max(A.rows(), A.cols())) *
                      singular_val.cwiseAbs().maxCoeff();

        // build the inverted singular value matrix S^+
        Eigen::Matrix<T, Eigen::Dynamic, 1> inv_singular(singular_val.size());
        for(Eigen::Index i = 0; i < singular_val.size(); ++i) {
            inv_singular(i) = (singular_val(i) > tol) ? T(1) / singular_val(i) : T(0);
        }

        // A^+ = V * S^+ * U^T
        return PinvType(V * inv_singular.asDiagonal() * U.transpose());
    }
} // namespace robospace

#endif
