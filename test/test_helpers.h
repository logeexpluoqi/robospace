/**
 * @file test_helpers.h
 * @brief Small test wrappers.
 *
 * Rationale: gtest assertion macros split their arguments on commas while Eigen
 * template arguments (e.g. block<3, 3>) and calls that specify the angle unit
 * explicitly (e.g. eul2rot<double, AngleUnit::DEG>) contain bare commas, so writing
 * them directly inside an assertion would be parsed as extra arguments. These
 * wrappers keep the assertions free of commas and readable.
 */

#ifndef ROBOSPACE_TEST_HELPERS_H
#define ROBOSPACE_TEST_HELPERS_H

#include <string>

#include "robospace/robomath.hpp"

namespace robospace_test {

    namespace rbs = robospace;

    /* -------------------------------------------------- vector / matrix builders */

    inline rbs::VecX<2, double> v2(double a, double b)
    {
        rbs::VecX<2, double> v;
        v << a, b;
        return v;
    }

    inline rbs::VecX<3, double> v3(double x, double y, double z)
    {
        rbs::VecX<3, double> v;
        v << x, y, z;
        return v;
    }

    inline rbs::VecX<6, double> v6(double x, double y, double z, double rx, double ry, double rz)
    {
        rbs::VecX<6, double> v;
        v << x, y, z, rx, ry, rz;
        return v;
    }

    inline rbs::VecX<3, double> zero3()
    {
        return rbs::VecX<3, double>::Zero();
    }

    inline rbs::MatX<3, 3, double> identity3()
    {
        return rbs::MatX<3, 3, double>::Identity();
    }

    inline rbs::MatX<4, 4, double> identity4()
    {
        return rbs::MatX<4, 4, double>::Identity();
    }

    /* -------------------------------------------------- transform block accessors */

    inline Eigen::Matrix3d rotationOf(const Eigen::Matrix4d &T)
    {
        return T.block<3, 3>(0, 0);
    }

    inline Eigen::Vector3d positionOf(const Eigen::Matrix4d &T)
    {
        return T.block<3, 1>(0, 3);
    }

    /* -------------------------------------------------- fixed-angle-unit wrappers */

    inline rbs::MatX<3, 3, double> eul2rotDeg(const rbs::VecX<3, double> &eul, const std::string &order = "ZYX")
    {
        return rbs::eul2rot<double, rbs::AngleUnit::DEG>(eul, order);
    }

    inline rbs::MatX<3, 3, double> eul2rotRad(const rbs::VecX<3, double> &eul, const std::string &order = "ZYX")
    {
        return rbs::eul2rot<double, rbs::AngleUnit::RAD>(eul, order);
    }

    inline rbs::VecX<3, double> rot2eulDeg(const rbs::MatX<3, 3, double> &R, const std::string &order = "ZYX")
    {
        return rbs::rot2eul<double, rbs::AngleUnit::DEG>(R, order);
    }

    inline rbs::VecX<3, double> rot2eulRad(const rbs::MatX<3, 3, double> &R, const std::string &order = "ZYX")
    {
        return rbs::rot2eul<double, rbs::AngleUnit::RAD>(R, order);
    }

    inline rbs::MatX<4, 4, double> pose2tformDeg(const rbs::VecX<6, double> &p, const std::string &order = "ZYX")
    {
        return rbs::trvec2tform<double, rbs::AngleUnit::DEG>(p, order);
    }

    inline rbs::MatX<4, 4, double> pose2tformRad(const rbs::VecX<6, double> &p, const std::string &order = "ZYX")
    {
        return rbs::trvec2tform<double, rbs::AngleUnit::RAD>(p, order);
    }

    inline rbs::VecX<6, double> tform2poseDeg(const rbs::MatX<4, 4, double> &T, const std::string &order = "ZYX")
    {
        return rbs::tform2trvec<double, rbs::AngleUnit::DEG>(T, order);
    }

    inline rbs::VecX<6, double> tform2poseRad(const rbs::MatX<4, 4, double> &T, const std::string &order = "ZYX")
    {
        return rbs::tform2trvec<double, rbs::AngleUnit::RAD>(T, order);
    }

    inline rbs::VecX<3, double> quat2eulDeg(const Eigen::Quaterniond &q, const std::string &order = "ZYX")
    {
        return rbs::quat2eul<double, rbs::AngleUnit::DEG>(q, order);
    }

    inline rbs::VecX<3, double> quat2eulRad(const Eigen::Quaterniond &q, const std::string &order = "ZYX")
    {
        return rbs::quat2eul<double, rbs::AngleUnit::RAD>(q, order);
    }

    inline Eigen::Quaterniond eul2quatDeg(const rbs::VecX<3, double> &eul, const std::string &order = "ZYX")
    {
        return rbs::eul2quat<double, rbs::AngleUnit::DEG>(eul, order);
    }

    inline Eigen::Quaterniond eul2quatRad(const rbs::VecX<3, double> &eul, const std::string &order = "ZYX")
    {
        return rbs::eul2quat<double, rbs::AngleUnit::RAD>(eul, order);
    }

    inline rbs::VecX<3, double> deg2rad3(const rbs::VecX<3, double> &v)
    {
        return rbs::deg2rad<3, double>(v);
    }

    inline rbs::VecX<3, double> rad2deg3(const rbs::VecX<3, double> &v)
    {
        return rbs::rad2deg<3, double>(v);
    }

    inline rbs::VecX<2, double> deg2rad2(const rbs::VecX<2, double> &v)
    {
        return rbs::deg2rad<2, double>(v);
    }

} // namespace robospace_test

#endif // ROBOSPACE_TEST_HELPERS_H
