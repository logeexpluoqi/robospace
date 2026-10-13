/**
 * @file demo_models.h
 * @brief SINGLE SOURCE OF TRUTH for the robot models used by the demonstration programs and by the
 *        MuJoCo exporter.
 *
 *        Both demo_*.cpp and mj_export.cpp include this header, so "the model a demo shows" and "the
 *        model the visualisation renders" are guaranteed to be the same table - they are literally the
 *        same code, not two hand-copied tables that can drift apart.
 *
 *        Every model is a REAL, PUBLISHED robot (or a sub-chain of one); the provenance, the DH
 *        convention and the external cross-check of each table are recorded next to the numbers.
 *        Lengths are mm and angles are degrees (AngleUnit::DEG), matching the library's conventions:
 *            modified DH (Craig): T(i-1, i) = Rx(alpha) * Dx(a) * Rz(theta) * Dz(d)
 *
 *        Tool path: each robot defines
 *            - q_init : the INITIAL joint configuration -> the initial pose fk(q_init), which is
 *                       ALSO sample 0 of the path, so the motion always reads as
 *                       "initial pose -> path -> end pose";
 *            - path   : the legs the TCP has to travel, in absolute base-frame coordinates, each leg
 *                       either STRAIGHT (linear position interpolation + quaternion slerp) or an
 *                       ARC about the base axis (PathBuilder::arc, a helix when it also rises);
 *            - move   : a human readable description of that motion.
 *        waypoints() turns (q_init, path) into the task-space samples of every leg; the demos then
 *        solve each of them with the library's ik() and report the tracking residual per waypoint,
 *        so the rendered motion and the printed motion are produced by the same numbers.
 */

#ifndef _DEMO_MODELS_H_
#define _DEMO_MODELS_H_

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "robospace/robospace.h"

namespace demo {

    namespace rbs = robospace;
    using rbs::AngleUnit;
    using rbs::JointType;

    /* ===================================================================== tool path ============ */

    /// @brief How a leg travels: a straight Cartesian move, or a swing about the base axis
    enum class LegKind {
        LINE, ///< straight line in position, slerp in orientation
        ARC,  ///< circular arc about the base z axis (see PathBuilder::arc)
    };

    /**
     * @brief One leg of a demonstration path: where the tool goes, and how finely the leg is sampled
     *
     * POSITION is absolute in the BASE frame (mm), exactly the frame the library's fk() reports in.
     * ORIENTATION is relative to the initial pose fk(q_init) and composed on the LEFT (deg):
     *     R_target = Rz(drz) * Ry(dry) * Rx(drx) * R_init      (ZYX)
     * so a leg with drx = dry = drz = 0 keeps the initial tool orientation, and the tool frame is
     * never re-defined - the path is a description of motion, not of a second robot model.
     *
     * A leg is traversed with a linear position interpolation and a quaternion slerp of the
     * orientation, so each leg is a Cartesian move made of `samples` samples; chaining several of
     * them (plus arcs, see PathBuilder) gives the large, curved, multi-segment motions the demos show.
     */
    struct PathPoint {
        double x = 0.0;    ///< tool x in the BASE frame (mm)
        double y = 0.0;    ///< tool y in the BASE frame (mm)
        double z = 0.0;    ///< tool z in the BASE frame (mm)
        double drx = 0.0;  ///< tool orientation offset from the initial pose, ZYX on the left (deg)
        double dry = 0.0;
        double drz = 0.0;
        LegKind kind = LegKind::LINE; ///< what kind of leg ends here
        int samples = 1;   ///< how many task-space samples this leg is discretised into (>= 1)
    };

    using Path = std::vector<PathPoint>;

    /**
     * @brief Fluent builder for a demonstration path - every leg continues from the previous end
     *
     *     PathBuilder b;
     *     b.to(520, -160, 320, 40)                       // straight leg to an absolute point
     *      .arc(0.0, 544.0, 150.0, 26, 5, 80.0)          // 150 deg arc about the base z axis
     *      .by(0, 60, 120, 30, 0, -20, 40);              // relative leg + orientation change
     */
    class PathBuilder {
    public:
        /// straight leg to the ABSOLUTE base-frame position (mm)
        PathBuilder &to(const double x, const double y, const double z, const int samples,
                        const double drx = 0.0, const double dry = 0.0, const double drz = 0.0)
        {
            path_.push_back({ x, y, z, drx, dry, drz, LegKind::LINE, samples });
            x_ = x;
            y_ = y;
            z_ = z;
            rx_ = drx;
            ry_ = dry;
            rz_ = drz;
            return *this;
        }

        /// straight leg RELATIVE to the current end of the path
        PathBuilder &by(const double dx, const double dy, const double dz, const int samples,
                        const double drx = 0.0, const double dry = 0.0, const double drz = 0.0)
        {
            return to(x_ + dx, y_ + dy, z_ + dz, samples, drx, dry, drz);
        }

        /**
         * @brief A circular arc about the BASE z axis, continuing from the current end of the path
         *
         * The tool keeps its CURRENT horizontal distance from the base axis and turns by `sweep` deg
         * about +z (positive = counter clockwise seen from above) while rising by `dz_delta` over the
         * whole arc - a helix, not a step, so the path stays continuous. Because the centre is the
         * base axis, the whole arm swings and the tool travels `radius * sweep` mm - this is what makes
         * the demo paths large - while the path table only has to name two angles. Use @ref by /
         * @ref to first if the radius should change.
         *
         * Discretised into `count` points of `steps` samples each; the tool orientation follows the arc
         * linearly: the yaw turns by a total of `drz` deg (set drz = sweep to make the tool YAW FOLLOW
         * the arc), the roll by `drx` and the pitch by `dry`, both composed on the LEFT of the current
         * orientation like every other leg (see PathPoint). Those three offsets are what lets a path
         * show a real CHANGE of tool orientation - a pure arc of positions would leave the wrist rigid.
         */
        PathBuilder &arc(const double dz_delta, const double sweep, const int count, const int steps,
                         const double drz = 0.0, const double drx = 0.0, const double dry = 0.0)
        {
            const double r = std::hypot(x_, y_);
            const double a0 = std::atan2(y_, x_);
            for(int k = 1; k <= count; ++k) {
                const double s = static_cast<double>(k) / static_cast<double>(count);
                const double a = a0 + s * sweep * rbs::kPi<double> / 180.0;
                path_.push_back({ r * std::cos(a), r * std::sin(a), z_ + dz_delta * s, rx_ + drx * s,
                                  ry_ + dry * s, rz_ + drz * s, LegKind::ARC, steps });
            }
            x_ = path_.back().x;
            y_ = path_.back().y;
            z_ = path_.back().z;
            rx_ = path_.back().drx;
            ry_ = path_.back().dry;
            rz_ = path_.back().drz;
            return *this;
        }

        const Path &path() const { return path_; }

    private:
        Path path_;                             ///< the legs built so far
        double x_ = 0.0, y_ = 0.0, z_ = 0.0;    ///< current end of the path (base frame, mm)
        double rx_ = 0.0, ry_ = 0.0, rz_ = 0.0; ///< current end of the path (orientation offset, deg)
    };

    /* ===================================================================== model provenance ==== */

    /**
     * @brief Everything the demo programs and the exporter need to know about one model
     *
     * @note q_init and PathPoint are plain numbers so that the struct stays independent of the link
     *       count; the callers convert q_init to VecX<LINK_NUM>.
     */
    struct Spec {
        std::string id;         ///< robot id used by the JSON and the renderer, e.g. "ur5"
        std::string demo;       ///< demo program that presents this model, e.g. "demo_ur5"
        std::string model;      ///< full model name, e.g. "Universal Robots UR5"
        std::string convention; ///< DH convention of the published table
        std::string source;     ///< where the parameters come from
        std::string check;      ///< the external cross-check that was run on the table
        std::string motion;     ///< "point_to_point" or "joint_space" (no Cartesian path exists)
        std::string move;       ///< human readable description of the path
        std::vector<double> q_init; ///< INITIAL joint configuration (deg / mm)
        Path path;              ///< Cartesian tool path in the base frame; empty when motion ==
                                ///< "joint_space" (that model has no Cartesian target at all)
    };

    /* ===================================================================== real robot models ==== */

    /**
     * @brief Universal Robots UR5 - 6 revolute joints, published STANDARD DH
     *
     * The `a` values are negative because UR publishes the shoulder/elbow offsets that way. The last
     * row has a_6 = alpha_6 = 0, so form_sdh()'s tool bias is the identity and the converted modified
     * DH chain is exactly equivalent to the standard DH model.
     * Joint ranges: all six joints +-360 deg (UR datasheet); reach 850 mm.
     * Source: Universal Robots, "DH parameters for calculations of kinematics and dynamics",
     *         cross-checked against the official ROS 2 description
     *         UniversalRobots/Universal_Robots_ROS2_Description (BSD-3-Clause,
     *         config/ur5/default_kinematics.yaml): the shoulder / upper_arm / forearm / wrist_1 /
     *         wrist_2 / wrist_3 joint origins there reproduce d1 / a2 / a3 / d4 / d5 / d6 =
     *         89.159 / -425 / -392.25 / 109.15 / 94.65 / 82.3 mm and alpha1 / alpha4 / alpha5 = +90 /
     *         +90 / -90 deg exactly. (Note: MuJoCo Menagerie ships the UR5e, NOT the UR5 - the
     *         e-series has different shoulder and wrist offsets and must not be used here.)
     * Check: the zero configuration puts tool0 at (-817.25, -191.45, ...) with |p| = 839.4 mm, within
     *        1.3 % of the published 850 mm reach; some configurations reach 931 mm.
     */
    inline std::vector<rbs::StandardDhLink<double>> ur5_table()
    {
        //        theta    d        a         alpha
        return {
            { 0.0, 89.159, 0.0, 90.0 },   //
            { 0.0, 0.0, -425.0, 0.0 },    //
            { 0.0, 0.0, -392.25, 0.0 },   //
            { 0.0, 109.15, 0.0, 90.0 },   //
            { 0.0, 94.65, 0.0, -90.0 },   //
            { 0.0, 82.3, 0.0, 0.0 },      //
        };
    }

    inline std::vector<rbs::RoboLink<double>> ur5_links()
    {
        return rbs::form_sdh<double, AngleUnit::DEG>(ur5_table(),
                                                     std::vector<JointType>(6, JointType::REVOLUTE),
                                                     std::vector<rbs::VecX<2, double>>(6, { -360.0, 360.0 }));
    }

    /// @brief KUKA LBR iiwa 7 R800 - 7 revolute joints, published MODIFIED DH (Craig)
    ///
    /// alpha = {0, -90, +90, +90, -90, -90, +90} deg, a = 0, d = {340, 0, 400, 0, 400, 0, 126} mm.
    /// Joint ranges (KUKA specification): A1/A3/A5 +-170 deg, A2/A4/A6 +-120 deg, A7 +-175 deg.
    /// Source: Zenodo "Inverse kinematics of the KUKA LBR iiwa R800" + IJOMAM singularity analysis
    ///         (the two sources agree on every alpha and d). Cross-checked against the open-source
    ///         IFL-CAMP/iiwa_stack URDF (BSD-2-Clause, iiwa_description/urdf/iiwa7.xacro): its joint
    ///         limits are +-170 / +-120 / +-170 / +-120 / +-170 / +-120 / +-175 deg - identical to the
    ///         KUKA ranges above - and its cumulative joint offsets reproduce the published d values,
    ///         d1 = 150 + 190 = 340, d3 = 210 + 190 = 400, d5 = 210 + 190 = 400 and
    ///         d7 = 81 + 45 = 126 mm (the +45 is that URDF's fixed link_ee offset).
    ///         (MuJoCo Menagerie ships the iiwa 14, whose offsets are larger: do not mix the two.)
    /// Check: the zero configuration puts the flange at exactly (0, 0, 1266) mm - KUKA publishes
    ///        "Mass A" = 1266 mm for the 7 R800 - and d3 + d5 = 800 mm, the arm plane of the "R800".
    /// Note on d7: 126 mm is the flange offset (it is what makes 340+400+400+126 = 1266 match the
    ///        KUKA dimension); some papers put the end frame on axis 7 instead, which gives d7 = 0.
    inline std::vector<rbs::RoboLink<double>> iiwa7_links()
    {
        return {
            { "A1", 0.0, 0.0, 340.0, 0.0, 0.0, { -170.0, 170.0 }, JointType::REVOLUTE },
            { "A2", -90.0, 0.0, 0.0, 0.0, 0.0, { -120.0, 120.0 }, JointType::REVOLUTE },
            { "A3", 90.0, 0.0, 400.0, 0.0, 0.0, { -170.0, 170.0 }, JointType::REVOLUTE },
            { "A4", 90.0, 0.0, 0.0, 0.0, 0.0, { -120.0, 120.0 }, JointType::REVOLUTE },
            { "A5", -90.0, 0.0, 400.0, 0.0, 0.0, { -170.0, 170.0 }, JointType::REVOLUTE },
            { "A6", -90.0, 0.0, 0.0, 0.0, 0.0, { -120.0, 120.0 }, JointType::REVOLUTE },
            { "A7", 90.0, 0.0, 126.0, 0.0, 0.0, { -175.0, 175.0 }, JointType::REVOLUTE },
        };
    }

    /// @brief The FIRST THREE joints of the same KUKA LBR iiwa 7 R800, used as a real 3R position arm
    ///
    /// This is not a robot anyone sells on its own; it is a genuine SUB-CHAIN of a real robot, and it
    /// is the honest way to demonstrate the rank deficiency: every `a` of the iiwa table is zero, so
    /// the end point (the origin of frame {3}) lies ON the axis of joint 3, its position Jacobian
    /// column vanishes and the tool point is confined to a sphere of radius d3 = 400 mm centred on
    /// frame {2}. No named industrial 3R robot with published DH parameters was found, so this
    /// sub-chain is used instead of inventing one.
    inline std::vector<rbs::RoboLink<double>> iiwa3_links()
    {
        return {
            { "A1", 0.0, 0.0, 340.0, 0.0, 0.0, { -170.0, 170.0 }, JointType::REVOLUTE },
            { "A2", -90.0, 0.0, 0.0, 0.0, 0.0, { -120.0, 120.0 }, JointType::REVOLUTE },
            { "A3", 90.0, 0.0, 400.0, 0.0, 0.0, { -170.0, 170.0 }, JointType::REVOLUTE },
        };
    }

    /// @brief Unimation PUMA 560 - 6 revolute joints, published STANDARD DH
    ///
    /// Values as used by the Robotics Toolbox for MATLAB (`mdl_puma560`) and MathWorks' DH examples.
    /// Joint limits are the RTB / Unimation ones: [-160,160], [-45,225], [-225,45], [-110,170],
    /// [-100,100], [-266,266] deg - note that the classic textbook "home" pose q2 = -90 deg is
    /// OUTSIDE the real PUMA 560 range.
    /// Source: Peter Corke, Robotics Toolbox (`mdl_puma560`); MathWorks DH parameter documentation.
    /// Check: the zero configuration gives the wrist centre (452.1, -150.05, 431.8) mm, |p| = 642.9 mm,
    ///        and q = {0, 45, -90, 0, 45, 0} reaches 876.8 mm against the published ~900 mm reach.
    /// Note: Craig's book uses d3 = 149.09 / d4 = 433.07 mm instead of 150.05 / 431.8 - the difference
    ///        is a frame-origin convention, not an error; this file consistently uses the RTB set.
    inline std::vector<rbs::StandardDhLink<double>> puma560_table()
    {
        //        theta    d        a        alpha
        return {
            { 0.0, 0.0, 0.0, 90.0 },      //
            { 0.0, 0.0, 431.8, 0.0 },     //
            { 0.0, 150.05, 20.3, -90.0 }, //
            { 0.0, 431.8, 0.0, 90.0 },    //
            { 0.0, 0.0, 0.0, -90.0 },     //
            { 0.0, 0.0, 0.0, 0.0 },       //
        };
    }

    inline std::vector<rbs::VecX<2, double>> puma560_qlim()
    {
        return {
            { -160.0, 160.0 }, { -45.0, 225.0 }, { -225.0, 45.0 },
            { -110.0, 170.0 }, { -100.0, 100.0 }, { -266.0, 266.0 },
        };
    }

    inline std::vector<rbs::RoboLink<double>> puma560_links()
    {
        return rbs::form_sdh<double, AngleUnit::DEG>(puma560_table(),
                                                     std::vector<JointType>(6, JointType::REVOLUTE),
                                                     puma560_qlim());
    }

    /// @brief PUMA 560 with a TILTED TOOL ROW (a_6 = 30 mm, alpha_6 = 20 deg) and a LOCKED tool link
    ///
    /// The tilted last row makes form_sdh()'s tool bias E = Rx(20 deg) * Dx(30 mm) non-trivial. The
    /// same transform is exactly the modified DH transform of one extra link with theta = d = 0 and
    /// qlim = {0, 0}, so appending that LOCKED link makes the 7-link chain equal to the
    /// tool-compensated 6-link model - i.e. the lock is what turns the standard DH tool bias into a
    /// real link, which is the whole point of this example.
    /// The last row's (a, alpha) values 30 mm / 20 deg are a MODELLING CHOICE (a deliberately
    /// non-trivial tool offset), not a PUMA 560 factory figure - a real PUMA 560 has a_6 = alpha_6 = 0.
    inline std::vector<rbs::StandardDhLink<double>> puma560_tool_table()
    {
        std::vector<rbs::StandardDhLink<double>> table = puma560_table();
        table[5].a = 30.0;
        table[5].alpha = 20.0;
        return table;
    }

    inline std::vector<rbs::RoboLink<double>> puma560_tool_links()
    {
        const std::vector<rbs::StandardDhLink<double>> table = puma560_tool_table();
        std::vector<rbs::RoboLink<double>> links = rbs::form_sdh<double, AngleUnit::DEG>(
                table, std::vector<JointType>(6, JointType::REVOLUTE), puma560_qlim());
        links.push_back({ "T", table[5].alpha, table[5].a, 0.0, 0.0, 0.0, { 0.0, 0.0 }, JointType::REVOLUTE });
        return links;
    }

    /// @brief AdeptOne SCARA - revolute, revolute, PRISMATIC, revolute, published STANDARD DH
    ///
    /// theta/d/a/alpha: row 1 = (q1, 877, 425, 180 deg), row 2 = (q2, 0, 375, 0), row 3 = PRISMATIC with
    /// d3 as the joint variable, row 4 = (q4, 200, 0, 0). Documented zero position: d3 = 100 mm,
    /// q4 = 90 deg.
    /// Source: Universitaet Hamburg, TAMS, "Introduction to Robotics" Assignment 2 (the assignment
    ///         carries the original AdeptOne drawing with the 425 / 375 / 877 / 200 mm dimensions).
    /// Check: at the zero position the tool point is 800 mm from the base axis, and a1 + a2 =
    ///        425 + 375 = 800 mm matches the published AdeptOne reach of ~800 mm.
    /// JOINT LIMITS: the AdeptOne factory limits could NOT be confirmed (the original AdeptOne-MV
    ///        instruction handbook exists but its joint-range section could not be retrieved, and no
    ///        SCARA was found that publishes BOTH a DH table and its limits). The ranges below are
    ///        therefore TYPICAL limits of a comparable SCARA class - specifically those of the Epson
    ///        LS6-B / Adept 550 (J1 +-132 deg, J2 +-150 deg, Z 200 mm, J4 +-360 deg) - and are a
    ///        MODELLING CHOICE, not AdeptOne factory data.
    inline std::vector<rbs::StandardDhLink<double>> adeptone_table()
    {
        //        theta   d        a       alpha
        return {
            { 0.0, 877.0, 425.0, 180.0 }, // theta1, d1, a1, alpha1
            { 0.0, 0.0, 375.0, 0.0 },     // theta2, d2, a2, alpha2
            { 0.0, 0.0, 0.0, 0.0 },       // prismatic: d3 is the joint variable
            { 0.0, 200.0, 0.0, 0.0 },     // theta4, d4, a4, alpha4
        };
    }

    inline std::vector<rbs::RoboLink<double>> adeptone_links()
    {
        const std::vector<JointType> types = { JointType::REVOLUTE, JointType::REVOLUTE, JointType::PRISMATIC,
                                               JointType::REVOLUTE };
        const std::vector<rbs::VecX<2, double>> qlim = {
            { -132.0, 132.0 }, { -150.0, 150.0 }, { 0.0, 200.0 }, { -360.0, 360.0 },
        };
        return rbs::form_sdh<double, AngleUnit::DEG>(adeptone_table(), types, qlim);
    }

    /// @brief Three-axis cartesian / gantry robot - 3 PRISMATIC joints
    ///
    /// A cartesian robot needs three ORTHOGONAL prismatic axes. Note that a DH table whose three
    /// prismatic rows all have alpha = 0 does NOT describe one: it collapses the three axes onto the
    /// same line. The orthogonal construction below (alpha = 0, -90, +90) is the standard one. Under
    /// modified DH the first joint axis is necessarily +-z0, so the resulting Jacobian is a CONSTANT
    /// orthogonal permutation matrix rather than the identity - the joints move the world z, y and x
    /// axes respectively, which is why the links are named after the axis they move.
    /// Source of the strokes: Yamaha XY-X / MXYx three-axis gantry catalogue (X travel 250-1250 mm,
    ///        Y 150-850 mm, Z 150-350 mm, i.e. 1000 / 700 / 200 mm of travel); no manufacturer
    ///        publishes a DH table for a gantry, so the DH structure is the standard construction and
    ///        only the STROKES come from the catalogue.
    /// Check: J = the constant permutation matrix [[0,0,1],[0,1,0],[1,0,0]] for every configuration,
    ///        rank 3, J^T J = I - the defining property of a cartesian robot.
    inline std::vector<rbs::RoboLink<double>> cartesian3_links()
    {
        return {
            { "Z", 0.0, 0.0, 0.0, 0.0, 0.0, { 0.0, 200.0 }, JointType::PRISMATIC },
            { "Y", -90.0, 0.0, 0.0, 90.0, 0.0, { 0.0, 700.0 }, JointType::PRISMATIC },
            { "X", 90.0, 0.0, 0.0, 0.0, 0.0, { 0.0, 1000.0 }, JointType::PRISMATIC },
        };
    }

    /* ===================================================================== paths ================ */

    /**
     * @brief The tool paths of the demos, in ABSOLUTE base-frame coordinates (mm)
     *
     * Every path starts where fk(q_init) already is (waypoints() anchors sample 0 there) and every
     * leg is verified to be reachable - `test/real_robot_test.cpp` re-runs all of them through ik()
     * and fails if a leg stops converging, so a path can never silently drift out of the workspace.
     * The `arc` legs swing the whole arm about the base axis, which is what makes the travels long
     * (now 2.0 ~ 5.8 m per robot, versus the ~0.1 m of the first version of this demo). Each path also
     * varies the TOOL ORIENTATION - the `arc` legs sweep drx/dry/drz (see PathBuilder::arc) and the
     * straight legs carry explicit orientation offsets - so the rendered tool frame turns and tilts
     * over the motion instead of translating rigidly. The two POSITION-task models (the SCARA and the
     * cartesian gantry, TASK_DIM = 3) have no Cartesian orientation in their path at all, so their tool
     * frame stays fixed - which is also what the library computes.
     */

    /// UR5: dive in low, then ONE continuous helical sweep that turns 205 deg about the base axis
    /// while rising, reverses 175 deg, and finally retracts inward. The tool YAW FOLLOWS the azimuth
    /// over the whole sweep and the tool PITCH swings out and back (+-60 deg) on top of it, so the
    /// rendered coordinate frame of the tool visibly turns and tilts - not just translates.
    /// The two long arcs are equal and opposite, so the tour reads as one clean loop, not a zig-zag;
    /// the middle 30 deg arc simply carries the sweep past the start azimuth instead of stopping short.
    /// |p| stays in 700 .. 810 mm (reach 850 mm); all joints are +-360 deg, so no orientation is barred.
    inline Path ur5_path()
    {
        PathBuilder b;
        b.to(-620.0, -450.0, 150.0, 38)                    // 伸向前下方（r = 766 mm，方位角 -144 deg）
         .arc(170.0, 175.0, 40, 5, 175.0, -60.0, 0.0)      // 绕基座回转 175 deg（工具偏航随方位角），螺旋上升 170 mm，俯仰 -60 deg
         .arc(40.0, 30.0, 14, 5, 30.0, 60.0, 0.0)          // 继续回转 30 deg，上升 40 mm，俯仰回抬 +60 deg
         .arc(-170.0, -175.0, 40, 5, -175.0, -40.0, 0.0)    // 反向回转 175 deg（工具随动），下降 170 mm，俯仰 -40 deg
         .to(-330.0, -200.0, 700.0, 34, 40.0, 0.0, -5.0);   // 内收并抬升（r = 386 mm），末段工具滚转 +40 deg
        return b.path();
    }

    /// KUKA LBR iiwa 7 R800: swings 150 deg OUT and 150 deg BACK about the base axis (equal and
    /// opposite, so the tour reads as one clean loop) with the tool YAW FOLLOWING THE AZIMUTH of its
    /// position (drz = azimuth). Following the azimuth keeps the wrist in its starting configuration
    /// instead of absorbing the whole swing, which matters because A2/A4/A6 are only +-120 deg - with a
    /// fully fixed orientation A6 pins on its limit and the path stops being trackable. A1 (±170 deg)
    /// keeps 20 deg of margin at the 150 deg swing. The tool PITCH additionally dips -35 deg and comes
    /// back +55 deg across the two arcs, so the tool frame visibly tilts as well as turns. It ends with
    /// a straight high retract at the start azimuth.
    inline Path iiwa7_path()
    {
        PathBuilder b;
        b.to(580.0, -215.0, 340.0, 38, 0.0, -20.0, -20.3)  // r = 619 mm，方位角 -20.3 deg
         .arc(140.0, 150.0, 36, 5, 150.0, 0.0, -35.0)      // 回转 150 deg（工具偏航随方位角），上升 140 mm，俯仰 -35 deg
         .arc(-140.0, -150.0, 36, 5, -150.0, 0.0, 55.0)    // 反向回转 150 deg（工具随动），俯仰回抬 +55 deg
         .to(320.0, -120.0, 700.0, 34, 0.0, 0.0, -20.0);   // 高位收臂（r = 342 mm）
        return b.path();
    }

    /// PUMA 560: the most constrained of the seven models - reach ~900 mm and a J1 of only +-160 deg,
    /// so the swing stays at 150 deg (leaving 12 % of J1) and the tool yaw follows the azimuth of its
    /// position (drz = azimuth - (-152.7 deg), the initial azimuth) instead of holding a fixed
    /// orientation: with a fixed orientation the wrist joints saturate, and with a swing beyond
    /// ~160 deg the tool leaves J1's reachable band altogether. The tool PITCH additionally dips
    /// -22 deg and comes back +18/-15/+8 deg over the three recovery legs, so the tool frame visibly
    /// tilts; every target stays at or below 84 % of the arm's reach, and even the tool-compensated
    /// variant (which distributes the joints differently) keeps every joint off its limit.
    inline Path puma560_path()
    {
        PathBuilder b;
        b.to(-300.0, -200.0, 480.0, 40, 0.0, 0.0, 6.4)     // 下沉到 r = 361 mm（|p| 820 -> 608 mm）
         .arc(125.0, -150.0, 30, 5, -150.0, 0.0, -22.0)    // 回转 150 deg 并螺旋上升 125 mm，工具随方位角偏航 ± 俯仰 -22 deg
         .to(150.0, 480.0, 640.0, 34, 0.0, 18.0, -134.7)   // 沿径向外伸并抬高（方位角 72.6 deg），俯仰回抬 +18 deg
         .to(60.0, 380.0, 440.0, 28, 0.0, -15.0, -126.3)   // 回撤 + 俯仰 -15 deg + 转腕（方位角 81.0 deg）
         .to(20.0, 500.0, 560.0, 32, 0.0, 8.0, -119.6);    // 越到左前方并抬高，俯仰 +8 deg（方位角 87.7 deg）
        return b.path();
    }

    /// AdeptOne SCARA: the largest planar path of the seven models. It starts at the fully-extended
    /// zero position (752 mm from the base axis of an 800 mm reach), so the first leg pulls IN to
    /// r = 475 mm, then the two arc legs swing +160 deg and -180 deg about the base axis, and a radial
    /// out-and-in pair widens the tour - ~3.9 m of TCP travel. The swing is asymmetric on purpose: J1 is
    /// limited to +-132 deg and at this radius the reachable azimuth band of the elbow branch is
    /// one-sided, so the outward swing has to go the way that keeps J1 inside its range. The Z axis
    /// (stroke 0..200 mm = tool height 477..677 mm) stays between 21 % and 82 % of its stroke, so the
    /// path never rides the end stops.
    ///
    /// NOTE on orientation: this is a POSITION task (TASK_DIM = 3), so the path is a sequence of
    /// positions only - drx/dry/drz would be discarded by waypoints(). J4 (the tool roll) has an
    /// all-zero position Jacobian column, so the minimum-norm ik() leaves it at its initial value and
    /// the rendered tool frame therefore does NOT turn: the SCARA has a rotational degree of freedom
    /// but no Cartesian-orientation task to exercise it, and fabricating tool rotation here would break
    /// the contract that the picture is exactly what the library computed.
    inline Path adeptone_path()
    {
        PathBuilder b;
        b.to(450.0, -153.8, 600.0, 40)                     // 内收到 r = 475 mm
         .arc(40.0, 160.0, 32, 5)                          // 绕基座轴正向回转 160 deg，上升 40 mm
         .arc(20.0, -180.0, 36, 5)                         // 反向回转 180 deg，再上升 20 mm
         .to(590.0, -190.0, 640.0, 34)                     // 沿径向外伸到 r = 620 mm（z = 640）
         .to(380.0, -115.0, 550.0, 30)                     // 收回到 r = 397 mm（z = 550）
         .by(0.0, 0.0, -30.0, 26);                         // 下降到 z = 520 mm（与原路径同一地板）
        return b.path();
    }

    /// Three-axis gantry: two rectangular tours plus diagonal legs inside the advertised strokes
    /// (X 0..1000, Y 0..700, Z 0..200 mm). ~5.2 m of travel, all of it prismatic, so every waypoint
    /// is solved in closed form - the strokes themselves are the only limits (all kept below 90 %).
    inline Path cartesian3_path()
    {
        PathBuilder b;
        b.to(900.0, 600.0, 70.0, 36)     // 右前上扬区
         .to(200.0, 600.0, 70.0, 40)     // X 反向 700 mm
         .to(200.0, 110.0, 180.0, 40)    // Y 反向 490 mm + Z 抬到高位
         .to(900.0, 110.0, 180.0, 40)    // X 再次 700 mm
         .to(900.0, 620.0, 120.0, 40)    // 折返：X 不动，Y +510 mm，Z 降
         .to(150.0, 620.0, 180.0, 40)    // X 再反向 750 mm
         .to(150.0, 60.0, 60.0, 40)      // Y 反向 560 mm，Z 到最低
         .to(950.0, 60.0, 90.0, 36)      // X 正向 800 mm
         .to(500.0, 350.0, 150.0, 30);   // 对角线回中
        return b.path();
    }

    /* ===================================================================== specs ================= */

    inline const Spec &ur5_spec()
    {
        static const Spec s{
            "ur5",
            "demo_ur5",
            "Universal Robots UR5",
            "standard DH (converted with form_sdh)",
            "Universal Robots, \"DH parameters for calculations of kinematics and dynamics\"",
            "zero pose |p| = 839.4 mm vs the published 850 mm reach (1.3 %); identical row by row to "
            "the official Universal_Robots_ROS2_Description URDF (BSD-3-Clause)",
            "point_to_point",
            "大范围立体路径（TCP 行程约 5.8 m）：前下方伸入 -> 绕基座轴回转 175°（工具偏航随方位角、俯仰 -60°）"
            "-> 继续回转 30°（俯仰回抬）-> 反向回转 175°（工具随动）-> 内收抬升并滚转手腕 +40°",
            { 20.0, -70.0, 100.0, -120.0, -90.0, 0.0 },
            ur5_path(),
        };
        return s;
    }

    inline const Spec &iiwa7_spec()
    {
        static const Spec s{
            "iiwa7",
            "demo_iiwa7",
            "KUKA LBR iiwa 7 R800",
            "modified DH (published as such, no conversion needed)",
            "Zenodo \"Inverse kinematics of the KUKA LBR iiwa R800\" + IJOMAM singularity analysis",
            "zero pose flange at exactly (0, 0, 1266) mm = KUKA's published dimension A; d3 + d5 = "
            "800 mm; limits and offsets confirmed by the iiwa_stack URDF (BSD-2-Clause)",
            "point_to_point",
            "冗余臂大范围路径（TCP 行程约 4.0 m）：前下方伸入 -> 绕基座轴回转 150°（工具偏航随方位角、俯仰 -35°）"
            "-> 反向回转 150°（工具随动、俯仰 +55°）-> 高位收臂（7 关节冗余解由库的数值 IK 逐点给出）",
            { 0.0, 60.0, 0.0, -60.0, 0.0, 60.0, 0.0 },
            iiwa7_path(),
        };
        return s;
    }

    inline const Spec &iiwa3_spec()
    {
        static const Spec s{
            "iiwa3",
            "demo_iiwa7",
            "KUKA LBR iiwa 7 R800, first three joints (real sub-chain)",
            "modified DH (sub-chain of the published iiwa table)",
            "same iiwa 7 R800 table as iiwa7; used here as a 3R position arm",
            "position rank(J) = 2 and the tool point stays on a sphere of radius d3 = 400 mm",
            "joint_space",
            "关节空间演示：q1 回转 + q2/q3 摆动；因位置秩为 2，末端点被约束在半径 400mm 的球面上，"
            "不存在任意 3 维笛卡尔目标位姿",
            { 20.0, 40.0, -30.0 },
            {}, // no Cartesian path exists for a rank deficient position arm
        };
        return s;
    }

    inline const Spec &puma560_spec()
    {
        static const Spec s{
            "puma560",
            "demo_puma560",
            "Unimation PUMA 560",
            "standard DH (converted with form_sdh)",
            "Peter Corke Robotics Toolbox mdl_puma560; MathWorks DH parameter documentation",
            "zero pose wrist centre (452.1, -150.05, 431.8) mm; q = {0,45,-90,0,45,0} reaches 876.8 mm",
            "point_to_point",
            "PUMA560 大范围路径（TCP 行程约 1.9 m）：下沉到 |p| = 608 mm -> 绕基座轴反向回转 150°（工具偏航随"
            "方位角、俯仰 -22°）并螺旋上升 125 mm -> 沿径向外伸抬高（俯仰 +18°）-> 回撤 + 转腕（俯仰 -15°）-> "
            "越到左前方并抬高（俯仰 +8°）",
            { 0.0, 90.0, -45.0, 0.0, 45.0, 0.0 },
            puma560_path(),
        };
        return s;
    }

    inline const Spec &puma560_tool_spec()
    {
        static const Spec s{
            "puma560_tool",
            "demo_puma560",
            "Unimation PUMA 560 + tilted tool row + locked tool link",
            "standard DH with a non-trivial tool row (a_6 = 30 mm, alpha_6 = 20 deg)",
            "PUMA 560 table as above; the tool row is a modelling choice, NOT a factory figure",
            "the locked link reproduces the standard DH tool bias: T(0,7) == T(0,6) * Rx(20 deg) * Dx(30 mm)",
            "point_to_point",
            "带偏置工具的 PUMA560：与 puma560 相同的 1.9 m 大范围路径，末端点带 30 mm / 20° 工具偏置",
            { 0.0, 90.0, -45.0, 0.0, 45.0, 0.0, 0.0 },
            puma560_path(),
        };
        return s;
    }

    inline const Spec &adeptone_spec()
    {
        static const Spec s{
            "scara4",
            "demo_scara",
            "AdeptOne SCARA (R-R-P-R)",
            "standard DH (converted with form_sdh)",
            "Universitaet Hamburg TAMS \"Introduction to Robotics\" Assignment 2 (AdeptOne drawing)",
            "zero position tool point 800 mm from the base axis = a1 + a2 = 425 + 375 mm",
            "point_to_point",
            "SCARA 大范围平面路径（约 3.9 m）：内收到 r = 475 mm -> 绕基座轴 +160° 与 -180° 双向回转"
            "（Z 轴同步升降）-> 径向外伸到 r = 620 mm 再收回到 r = 397 mm -> 下降归位"
            "（位置任务，无姿态自由度参与：J4 位置列恒为 0，工具坐标系不转动）",
            { 0.0, -40.0, 150.0, 0.0 },
            adeptone_path(),
        };
        return s;
    }

    inline const Spec &cartesian3_spec()
    {
        static const Spec s{
            "cartesian3",
            "demo_cartesian",
            "Three-axis cartesian robot (3 prismatic axes)",
            "standard DH structure with orthogonal axes (no published gantry DH exists)",
            "Yamaha XY-X / MXYx three-axis gantry catalogue (X 1000 mm, Y 700 mm, Z 200 mm travel)",
            "J is the constant permutation matrix [[0,0,1],[0,1,0],[1,0,0]], rank 3, J^T J = I",
            "point_to_point",
            "直角坐标机器人全行程巡游（TCP 行程约 5.2 m，七个机型里最长）：两圈矩形巡回 + 对角线，"
            "全部落在厂商公布的行程内",
            { 150.0, 500.0, 800.0 },
            cartesian3_path(),
        };
        return s;
    }

    /* ===================================================================== motion ================ */

    /// @brief Task-space samples of a path, plus the leg each sample belongs to
    template<int D>
    struct PathSamples {
        std::vector<rbs::VecX<D, double>> poses; ///< sample 0 is the INITIAL pose fk(q_init)
        std::vector<int> leg;                    ///< leg index of each sample (0 for sample 0)
    };

    /**
     * @brief Discretise a DEMONSTRATION PATH into the task-space targets that ik() has to track
     *
     * Sample 0 is the INITIAL pose fk(q_init) - the anchor every path starts from, so the motion is
     * always presented as "initial pose -> path -> final pose". Every leg is then walked with a
     * linear position interpolation and a quaternion slerp of the orientation, giving `samples`
     * targets per leg (the leg's end point included).
     *
     * The path positions are absolute base-frame coordinates and the orientation offsets are composed
     * on the LEFT with the initial orientation (see PathPoint), so the returned targets are already
     * exactly the poses the chain must reach - the caller can hand them straight to ik() and compare
     * the result with fk() to measure the tracking error.
     *
     * @param chain  the robot (used for fk(); the path itself is robot independent data)
     * @param q_init INITIAL joint configuration
     * @param path   the legs to walk (empty gives only sample 0)
     * @return the samples and the leg each of them came from
     */
    template<typename ChainT>
    PathSamples<ChainT::task_dim> waypoints(ChainT &chain,
                                            const rbs::VecX<ChainT::link_num, double> &q_init,
                                            const Path &path)
    {
        using VecD = rbs::VecX<ChainT::task_dim, double>;
        using Vec3 = rbs::VecX<3, double>;
        using Mat3 = rbs::MatX<3, 3, double>;
        using Mat4 = rbs::MatX<4, 4, double>;

        PathSamples<ChainT::task_dim> out;

        const rbs::PoseVec<double> p_init = chain.fk(q_init, false, "ZYX");
        const Mat4 T_init = rbs::trvec2tform<double, AngleUnit::DEG>(p_init, "ZYX");
        const Mat3 R_init = T_init.template block<3, 3>(0, 0);

        // the pose a leg asks for: absolute base-frame position + orientation offset on the LEFT
        const auto leg_pose = [&](const PathPoint &pp) {
            Mat4 T = Mat4::Identity();
            T.template block<3, 3>(0, 0) =
                    rbs::eul2rot<double, AngleUnit::DEG>(Vec3{ pp.drx, pp.dry, pp.drz }, "ZYX") * R_init;
            T.template block<3, 1>(0, 3) = Vec3{ pp.x, pp.y, pp.z };
            return T;
        };
        const auto push = [&](const Mat4 &T, const int leg) {
            const rbs::PoseVec<double> pose = rbs::tform2trvec<double, AngleUnit::DEG>(T, "ZYX");
            VecD pt;
            if constexpr(ChainT::task_dim == 6) {
                pt = pose;
            } else {
                pt = pose.template head<3>();
            }
            out.poses.push_back(pt);
            out.leg.push_back(leg);
        };

        push(T_init, 0); // the anchor: sample 0 is the initial pose itself, before any leg moves

        Mat4 T_prev = T_init;
        for(std::size_t i = 0; i < path.size(); ++i) {
            const PathPoint &pp = path[i];
            const Mat4 T_end = leg_pose(pp);
            const int n = std::max(1, pp.samples);
            const Eigen::Quaterniond qa(rbs::rot2quat<double>(T_prev.template block<3, 3>(0, 0)));
            const Eigen::Quaterniond qb(rbs::rot2quat<double>(T_end.template block<3, 3>(0, 0)));
            const Vec3 p_from = T_prev.template block<3, 1>(0, 3);
            const Vec3 p_to = T_end.template block<3, 1>(0, 3);

            for(int k = 1; k <= n; ++k) {
                const double s = static_cast<double>(k) / static_cast<double>(n);
                Mat4 Tk = Mat4::Identity();
                Tk.template block<3, 3>(0, 0) = qa.slerp(s, qb).toRotationMatrix();
                Tk.template block<3, 1>(0, 3) = p_from + s * (p_to - p_from);
                push(Tk, static_cast<int>(i) + 1);
            }
            T_prev = T_end;
        }
        return out;
    }

    /// @brief Euclidean length of a task-space path and the diagonal of its bounding box (mm)
    template<typename VecD>
    void path_metrics(const std::vector<VecD> &pts, double &length, double &excursion)
    {
        length = 0.0;
        excursion = 0.0;
        if(pts.empty()) {
            return;
        }
        rbs::VecX<3, double> lo = pts.front().template head<3>();
        rbs::VecX<3, double> hi = lo;
        for(std::size_t k = 1; k < pts.size(); ++k) {
            length += (pts[k].template head<3>() - pts[k - 1].template head<3>()).norm();
            lo = lo.cwiseMin(pts[k].template head<3>());
            hi = hi.cwiseMax(pts[k].template head<3>());
        }
        excursion = (hi - lo).norm();
    }

    /**
     * @brief How far a configuration sits inside its joint limits: 1.0 means "exactly on a limit"
     *
     * Reported for every path the demos track, so "the path is large" comes with the evidence that it
     * is still inside the workspace instead of being asserted. Rigidly locked links (qlim = {c, c})
     * have no range and are skipped, which is why they can never dominate the number.
     *
     * @param chain the robot
     * @param q     the configuration
     * @param joint receives the index of the most heavily used joint (unchanged if none qualifies)
     * @return the largest |q_j - centre_j| / half_range_j over all joints
     */
    template<typename ChainT>
    double limit_utilisation(ChainT &chain, const rbs::VecX<ChainT::link_num, double> &q, int &joint)
    {
        double worst = 0.0;
        for(int j = 0; j < ChainT::link_num; ++j) {
            const rbs::VecX<2, double> lim = chain.links()[static_cast<std::size_t>(j)].qlim(AngleUnit::DEG);
            const double half = 0.5 * (lim(1) - lim(0));
            if(half <= 0.0) {
                continue; // a locked link has no range; it can not be "close to a limit"
            }
            const double frac = std::abs(q(j) - 0.5 * (lim(1) + lim(0))) / half;
            if(frac > worst) {
                worst = frac;
                joint = j;
            }
        }
        return worst;
    }

    /// @brief Rotation angle (deg) between two poses' orientations, Frobenius metric
    ///        ||Ra - Rb||_F = 2*sqrt(2)*sin(angle/2) (the acos((tr-1)/2) form floors at ~1e-6 deg)
    inline double rotation_angle_deg(const rbs::MatX<3, 3, double> &Ra, const rbs::MatX<3, 3, double> &Rb)
    {
        const double s = std::clamp((Ra - Rb).norm() / (2.0 * std::sqrt(2.0)), -1.0, 1.0);
        return 2.0 * std::asin(s) * 180.0 / rbs::kPi<double>;
    }

    /// @brief Convert a std::vector spec field to a fixed-size library vector
    template<int N>
    rbs::VecX<N, double> to_vec(const std::vector<double> &v)
    {
        rbs::VecX<N, double> out = rbs::VecX<N, double>::Zero();
        const int n = std::min<int>(N, static_cast<int>(v.size()));
        for(int i = 0; i < n; ++i) {
            out(i) = v[static_cast<std::size_t>(i)];
        }
        return out;
    }

} // namespace demo

#endif // _DEMO_MODELS_H_
