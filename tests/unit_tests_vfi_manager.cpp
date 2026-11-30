/*
#    Copyright (c) 2024-2026 Adorno-Lab
#
#    robot_constraint_manager is free software: you can redistribute it and/or modify
#    it under the terms of the GNU Lesser General Public License as published by
#    the Free Software Foundation, either version 3 of the License, or
#    (at your option) any later version.
#
#    robot_constraint_manager is distributed in the hope that it will be useful,
#    but WITHOUT ANY WARRANTY; without even the implied warranty of
#    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
#    GNU Lesser General Public License for more details.
#
#    You should have received a copy of the GNU Lesser General Public License
#    along with robot_constraint_manager.  If not, see <https://www.gnu.org/licenses/>.
#
# ################################################################
#
#   Author: Juan Jose Quiroz Omana (email: juanjose.quirozomana@manchester.ac.uk)
#
# ################################################################
*/

// Characterization tests of the VFI inequalities built by VFI_manager. Each row (A, b) is compared with a
// reference: the distance Jacobian is obtained by central finite differences of the distance function, and the
// residual is computed from the workspace derivative using the residual methods of DQ_Kinematics.
// The tests cover the three paths that build VFIs: the build data (ENVIRONMENT_TO_ROBOT and ROBOT_TO_ROBOT),
// and the deprecated add_vfi_constraint().

#include <gtest/gtest.h>
#include <dqrobotics/DQ.h>
#include <dqrobotics/robots/FrankaEmikaPandaRobot.h>
#include <dqrobotics/robot_modeling/DQ_SerialManipulatorMDH.h>
#include <dqrobotics_extensions/robot_constraint_manager/vfi_manager.hpp>
#include <dqrobotics_extensions/robot_constraint_manager/numpy.hpp>
#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

using namespace DQ_robotics;
using namespace DQ_robotics_extensions;
using namespace Eigen;

namespace {

using VFI_CLASS = VFI_Framework::VFI_CLASS;
using DIRECTION = VFI_Framework::DIRECTION;

struct EnvironmentCase{
    std::string tag;
    VFI_CLASS vfi_class;
    DQ workspace_pose;
    DQ workspace_attached_direction;
    DQ robot_attached_direction;
    DQ workspace_derivative;
    double safe_distance;
    double buffer;
    double vfi_gain;
};

// Exposes the protected methods that compute the geometry of the VFIs.
class VFIManagerProbe : public VFI_manager
{
public:
    using VFI_manager::VFI_manager;
    using VFI_manager::VFI_DISTANCE_DATA;
    using VFI_manager::_compute_environment_to_robot_data;
    using VFI_manager::_compute_rpoint_to_rpoint;
};

struct ReferenceRow{
    RowVectorXd A;
    double b;
};

class VFIManagerCharacterizationTest : public testing::Test {
protected:
    std::shared_ptr<DQ_SerialManipulatorMDH> robot_ =
        std::make_shared<DQ_SerialManipulatorMDH>(FrankaEmikaPandaRobot::kinematics());
    const int n_ = 7;
    const VectorXd q_ = (VectorXd(7) << 0.1, -0.5, 0.2, -2.0, 0.3, 1.5, 0.4).finished();
    const int joint_index_ = 6;
    // The offset has a rotation, so the robot line is not aligned with the z-axis of the last frame.
    const DQ offset_rotation_ = cos(0.15) + i_*sin(0.15);
    const DQ offset_ = offset_rotation_ + 0.5*E_*(0.05*k_)*offset_rotation_;

    const std::vector<DIRECTION> directions_ = {DIRECTION::RESTRICTED_ZONE, DIRECTION::SAFE_ZONE};

    static constexpr double h_q_ = 1e-6;    // Finite-difference step in the configuration
    static constexpr double tolerance_ = 1e-7;

    std::vector<EnvironmentCase> environment_cases() const
    {
        const DQ r_plane = cos(0.3) + i_*sin(0.3);
        const DQ r_line  = cos(0.2) + k_*sin(0.2);
        const DQ r_angle = cos(0.1) + j_*sin(0.1);
        return {
            {"RPOINT_TO_POINT", VFI_CLASS::RPOINT_TO_POINT,
             1 + 0.5*E_*(0.4*i_ + 0.2*j_ + 0.6*k_), k_, k_,
             0.1*i_ - 0.2*j_ + 0.05*k_,                     // Point derivative
             0.1, 0.02, 2.0},
            {"RPOINT_TO_PLANE", VFI_CLASS::RPOINT_TO_PLANE,
             r_plane + 0.5*E_*(0.1*k_)*r_plane, k_, k_,
             0.1*i_ + E_*0.05,                              // Plane derivative: n_dot + E_*d_dot
             0.05, 0.01, 1.5},
            {"RPOINT_TO_LINE", VFI_CLASS::RPOINT_TO_LINE,
             r_line + 0.5*E_*(0.5*i_)*r_line, j_, k_,
             0.1*k_ + E_*(0.05*i_ - 0.02*j_),               // Line derivative: l_dot + E_*m_dot
             0.1, 0.01, 2.0},
            {"RLINE_TO_LINE_ANGLE", VFI_CLASS::RLINE_TO_LINE_ANGLE,
             r_angle, k_, k_,
             0.1*i_ + 0.05*j_,                              // Line direction derivative
             20.0, 2.0, 1.0},                               // safe_distance and buffer in degrees
        };
    }

    DQ robot_pose(const VectorXd& q) const
    {
        return robot_->fkm(q, joint_index_)*offset_;
    }

    static DQ rotate(const DQ& pose, const DQ& direction)
    {
        return pose.P()*direction*pose.P().conj();
    }

    // The function constrained by the VFI: the squared distance for RPOINT_TO_POINT and RPOINT_TO_LINE, the
    // distance for RPOINT_TO_PLANE, and f = ||lz - l||^2 for RLINE_TO_LINE_ANGLE.
    double distance_function(const EnvironmentCase& c, const VectorXd& q) const
    {
        const DQ x = robot_pose(q);
        const DQ t = x.translation();
        const DQ& xw = c.workspace_pose;
        switch (c.vfi_class) {
        case VFI_CLASS::RPOINT_TO_POINT:
            return vec4(t - xw.translation()).squaredNorm();
        case VFI_CLASS::RPOINT_TO_PLANE:
        {
            const DQ n = rotate(xw, c.workspace_attached_direction);
            const double d = vec4(xw.translation()).dot(vec4(n));
            return vec4(t).dot(vec4(n)) - d;
        }
        case VFI_CLASS::RPOINT_TO_LINE:
        {
            const DQ l = rotate(xw, c.workspace_attached_direction);
            const DQ m = cross(xw.translation(), l);
            return vec4(cross(t, l) - m).squaredNorm();
        }
        case VFI_CLASS::RLINE_TO_LINE_ANGLE:
        {
            const DQ lz = rotate(x, c.robot_attached_direction);
            const DQ l = rotate(xw, c.workspace_attached_direction);
            return vec4(lz - l).squaredNorm();
        }
        default:
            throw std::runtime_error("distance_function: unsupported VFI class");
        }
    }

    // The residual, which is the part of the time derivative of the constrained function caused by the motion of
    // the workspace primitive. It is computed from the workspace derivative.
    double residual(const EnvironmentCase& c, const VectorXd& q) const
    {
        const DQ x = robot_pose(q);
        const DQ t = x.translation();
        const DQ& xw = c.workspace_pose;
        const DQ& dw = c.workspace_derivative;
        switch (c.vfi_class) {
        case VFI_CLASS::RPOINT_TO_POINT:
            return DQ_Kinematics::point_to_point_residual(t, xw.translation(), dw);
        case VFI_CLASS::RPOINT_TO_PLANE:
            return DQ_Kinematics::point_to_plane_residual(t, dw);
        case VFI_CLASS::RPOINT_TO_LINE:
        {
            const DQ l = rotate(xw, c.workspace_attached_direction);
            const DQ workspace_line = l + E_*cross(xw.translation(), l);
            return DQ_Kinematics::point_to_line_residual(t, workspace_line, dw);
        }
        case VFI_CLASS::RLINE_TO_LINE_ANGLE:
        {
            const DQ robot_line = rotate(x, c.robot_attached_direction);
            const DQ workspace_line = rotate(xw, c.workspace_attached_direction);
            return DQ_Kinematics::line_to_line_angle_residual(robot_line, workspace_line, dw);
        }
        default:
            throw std::runtime_error("residual: unsupported VFI class");
        }
    }

    // Converts a safe distance or a buffer to the units of the constrained function.
    static double to_function_units(const VFI_CLASS& vfi_class, const double& value)
    {
        switch (vfi_class) {
        case VFI_CLASS::RPOINT_TO_POINT:
        case VFI_CLASS::RPOINT_TO_LINE:
            return value*value;
        case VFI_CLASS::RPOINT_TO_PLANE:
            return value;
        case VFI_CLASS::RLINE_TO_LINE_ANGLE:
            return 2 - 2*cos(value*(M_PI/180));
        default:
            throw std::runtime_error("to_function_units: unsupported VFI class");
        }
    }

    template<typename F>
    RowVectorXd finite_difference_jacobian(const F& f) const
    {
        RowVectorXd J(n_);
        for (int i = 0; i < n_; i++)
        {
            const VectorXd dq = h_q_*VectorXd::Unit(n_, i);
            J(i) = (f(q_ + dq) - f(q_ - dq))/(2*h_q_);
        }
        return J;
    }

    ReferenceRow reference_row(const EnvironmentCase& c, const DIRECTION& direction, const double& buffer) const
    {
        const RowVectorXd Jd = finite_difference_jacobian([&](const VectorXd& q){ return distance_function(c, q); });
        const double zeta = residual(c, q_);
        const double error = distance_function(c, q_) - to_function_units(c.vfi_class, c.safe_distance);
        const double function_buffer = to_function_units(c.vfi_class, buffer);
        if (direction == DIRECTION::RESTRICTED_ZONE)
            return {-Jd, c.vfi_gain*(error - function_buffer) + zeta};
        return {Jd, -(c.vfi_gain*(error + function_buffer) + zeta)};
    }

    VFI_manager::VFI_BUILD_DATA environment_build_data(const EnvironmentCase& c, const DIRECTION& direction) const
    {
        VFI_manager::VFI_BUILD_DATA data;
        data.vfi_type = VFI_Framework::VFI_TYPE::ENVIRONMENT_TO_ROBOT;
        data.vfi_class = c.vfi_class;
        data.direction = direction;
        data.safe_distance = c.safe_distance;
        data.buffer = c.buffer;
        data.vfi_gain = c.vfi_gain;
        data.joint_index_one = joint_index_;
        data.joint_index_two = -1;
        data.robot_index_one = 0;
        data.robot_index_two = -1;
        data.primitive_offsets_one = {offset_};
        data.primitive_offsets_two = {DQ(-1)};
        data.robot_attached_direction = c.robot_attached_direction;
        data.environment_attached_direction = c.workspace_attached_direction;
        data.workspace_derivative = c.workspace_derivative;
        data.environment_poses = {c.workspace_pose};
        data.tag = c.tag;
        return data;
    }

    void expect_single_row(const std::tuple<MatrixXd, VectorXd>& constraints,
                           const ReferenceRow& reference,
                           const double& b_tolerance = tolerance_) const
    {
        const auto& [A, b] = constraints;
        ASSERT_EQ(A.rows(), 1);
        ASSERT_EQ(A.cols(), n_);
        ASSERT_EQ(b.size(), 1);
        EXPECT_LT((A.row(0) - reference.A).cwiseAbs().maxCoeff(), tolerance_)
            << "A = " << A << "\nreference = " << reference.A;
        EXPECT_NEAR(b(0), reference.b, b_tolerance);
    }

    // Robot-to-robot case: a point attached to the second joint and a point attached to the last joint.
    const int joint_index_two_ = 1;
    const DQ offset_two_ = 1 + 0.5*E_*(-0.1*k_);

    double robot_to_robot_squared_distance(const VectorXd& q) const
    {
        const DQ t1 = (robot_->fkm(q, joint_index_two_)*offset_two_).translation();
        const DQ t2 = robot_pose(q).translation();
        return vec4(t1 - t2).squaredNorm();
    }

    VFI_manager::VFI_BUILD_DATA robot_to_robot_build_data() const
    {
        VFI_manager::VFI_BUILD_DATA data;
        data.vfi_type = VFI_Framework::VFI_TYPE::ROBOT_TO_ROBOT;
        data.vfi_class = VFI_CLASS::RPOINT_TO_POINT;
        // Current behaviour: ROBOT_TO_ROBOT ignores the direction and the buffer. They are set to values that
        // would change the constraint if they were used.
        data.direction = DIRECTION::SAFE_ZONE;
        data.safe_distance = 0.3;
        data.buffer = 0.05;
        data.vfi_gain = 1.5;
        data.joint_index_one = joint_index_two_;
        data.joint_index_two = joint_index_;
        data.robot_index_one = 0;
        data.robot_index_two = 0;
        data.primitive_offsets_one = {offset_two_};
        data.primitive_offsets_two = {offset_};
        data.robot_attached_direction = DQ(-1);
        data.environment_attached_direction = DQ(-1);
        data.workspace_derivative = DQ(0);
        data.environment_poses = {DQ(-1)};
        data.tag = "R2R";
        return data;
    }
};

//----------------------Inequalities----------------------------------------

TEST_F(VFIManagerCharacterizationTest, BuildDataEnvironmentToRobotMatchesReference)
{
    for (const auto& c : environment_cases())
    {
        for (const auto& direction : directions_)
        {
            SCOPED_TRACE(c.tag + " " + VFI_Framework::map_vfiDirection_to_string(direction));
            VFI_manager vfi_manager(n_);
            vfi_manager.add_vfi_constraint(environment_build_data(c, direction), 0, robot_, q_, robot_, q_);
            expect_single_row(vfi_manager.get_inequality_constraints(), reference_row(c, direction, c.buffer));
        }
    }
}

TEST_F(VFIManagerCharacterizationTest, DeprecatedAddVfiConstraintMatchesReference)
{
    const DQ x = robot_pose(q_);
    const MatrixXd J = haminus8(offset_)*robot_->pose_jacobian(q_, joint_index_);
    for (const auto& c : environment_cases())
    {
        for (const auto& direction : directions_)
        {
            SCOPED_TRACE(c.tag + " " + VFI_Framework::map_vfiDirection_to_string(direction));
            VFI_manager vfi_manager(n_);
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
            vfi_manager.add_vfi_constraint(c.tag, 0, direction, c.vfi_class, c.safe_distance, c.vfi_gain,
                                           J, x, c.robot_attached_direction,
                                           c.workspace_pose, c.workspace_attached_direction, c.workspace_derivative);
#pragma GCC diagnostic pop
            // The deprecated method does not use a buffer.
            expect_single_row(vfi_manager.get_inequality_constraints(), reference_row(c, direction, 0.0));
        }
    }
}

TEST_F(VFIManagerCharacterizationTest, BuildDataRobotToRobotMatchesReference)
{
    const auto data = robot_to_robot_build_data();
    VFI_manager vfi_manager(n_);
    vfi_manager.add_vfi_constraint(data, 0, robot_, q_, robot_, q_);

    const RowVectorXd Jd = finite_difference_jacobian([&](const VectorXd& q){ return robot_to_robot_squared_distance(q); });
    const double error = robot_to_robot_squared_distance(q_) - data.safe_distance*data.safe_distance;
    expect_single_row(vfi_manager.get_inequality_constraints(), {-Jd, data.vfi_gain*error});
}

//----------------------Log data----------------------------------------

TEST_F(VFIManagerCharacterizationTest, LogDataMatchesReference)
{
    for (const auto& c : environment_cases())
    {
        SCOPED_TRACE(c.tag);
        VFI_manager vfi_manager(n_);
        vfi_manager.add_vfi_constraint(environment_build_data(c, DIRECTION::RESTRICTED_ZONE), 0, robot_, q_, robot_, q_);
        const auto [distance, square_distance, distance_error, square_distance_error, angle, vfi_class] =
            vfi_manager.get_vfi_log_data(c.tag);

        const double value = distance_function(c, q_);
        switch (c.vfi_class) {
        case VFI_CLASS::RPOINT_TO_POINT:
        case VFI_CLASS::RPOINT_TO_LINE:
            EXPECT_NEAR(distance, std::sqrt(value), 1e-12);
            EXPECT_NEAR(square_distance, value, 1e-12);
            EXPECT_NEAR(distance_error, std::sqrt(value) - c.safe_distance, 1e-12);
            EXPECT_NEAR(square_distance_error, value - c.safe_distance*c.safe_distance, 1e-12);
            EXPECT_EQ(angle, -1);
            // Current behaviour: RPOINT_TO_LINE is logged as RPOINT_TO_POINT.
            EXPECT_EQ(vfi_class, "RPOINT_TO_POINT");
            break;
        case VFI_CLASS::RPOINT_TO_PLANE:
            EXPECT_NEAR(distance, value, 1e-12);
            EXPECT_NEAR(square_distance, value*value, 1e-12);
            EXPECT_NEAR(distance_error, value - c.safe_distance, 1e-12);
            EXPECT_EQ(square_distance_error, -1);
            EXPECT_EQ(angle, -1);
            EXPECT_EQ(vfi_class, "RPOINT_TO_PLANE");
            break;
        case VFI_CLASS::RLINE_TO_LINE_ANGLE:
        {
            const double cos_phi = vec4(rotate(robot_pose(q_), c.robot_attached_direction))
                                       .dot(vec4(rotate(c.workspace_pose, c.workspace_attached_direction)));
            EXPECT_NEAR(distance, value, 1e-12);
            EXPECT_EQ(square_distance, -1);
            EXPECT_NEAR(distance_error, value - to_function_units(c.vfi_class, c.safe_distance), 1e-12);
            EXPECT_EQ(square_distance_error, -1);
            EXPECT_NEAR(angle, std::acos(std::clamp(cos_phi, -1.0, 1.0)), 1e-10);
            EXPECT_EQ(vfi_class, "RLINE_TO_LINE_ANGLE");
            break;
        }
        default:
            FAIL() << "Unexpected VFI class";
        }
    }
}

TEST_F(VFIManagerCharacterizationTest, LogDataRobotToRobotMatchesReference)
{
    const auto data = robot_to_robot_build_data();
    VFI_manager vfi_manager(n_);
    vfi_manager.add_vfi_constraint(data, 0, robot_, q_, robot_, q_);
    const auto [distance, square_distance, distance_error, square_distance_error, angle, vfi_class] =
        vfi_manager.get_vfi_log_data(data.tag);

    const double value = robot_to_robot_squared_distance(q_);
    EXPECT_NEAR(distance, std::sqrt(value), 1e-12);
    EXPECT_NEAR(square_distance, value, 1e-12);
    EXPECT_NEAR(distance_error, std::sqrt(value) - data.safe_distance, 1e-12);
    EXPECT_NEAR(square_distance_error, value - data.safe_distance*data.safe_distance, 1e-12);
    EXPECT_EQ(angle, -1);
    EXPECT_EQ(vfi_class, "RPOINT_TO_POINT");
}

//----------------------Second-order term Jd_dot*q_dot----------------------------------------
// The term Jd_dot*q_dot is compared with the second derivative of the distance function along q(tau) = q + tau*q_dot.
// Since q_ddot = 0 along this path, D_ddot = Jd_dot*q_dot when the workspace is static.

class VFIManagerSecondOrderTest : public VFIManagerCharacterizationTest {
protected:
    const VectorXd q_dot_ = (VectorXd(7) << 0.3, -0.2, 0.5, 0.1, -0.4, 0.25, 0.6).finished();
    static constexpr double h_ = 1e-4;   // Finite-difference step along q(tau)

    template<typename F>
    double second_derivative_along_q_dot(const F& f) const
    {
        return (f(q_ + h_*q_dot_) - 2*f(q_) + f(q_ - h_*q_dot_))/(h_*h_);
    }

    // The pose Jacobian and its time derivative of a frame attached to joint_index, with columns for every joint.
    std::tuple<MatrixXd, MatrixXd> pose_jacobian_and_derivative(const int& joint_index, const DQ& offset) const
    {
        const MatrixXd J = haminus8(offset)*robot_->pose_jacobian(q_, joint_index);
        const MatrixXd J_dot = haminus8(offset)*robot_->pose_jacobian_derivative(q_, q_dot_, joint_index);
        return {Numpy::resize(J, 8, n_), Numpy::resize(J_dot, 8, n_)};
    }

    EnvironmentCase static_point_case() const
    {
        return {"RPOINT_TO_POINT", VFI_CLASS::RPOINT_TO_POINT,
                1 + 0.5*E_*(0.4*i_ + 0.2*j_ + 0.6*k_), k_, k_, DQ(0), 0.1, 0.02, 2.0};
    }

    VFIManagerProbe::VFI_DISTANCE_DATA compute_environment_to_robot(const EnvironmentCase& c,
                                                                    const MatrixXd& J,
                                                                    const MatrixXd& J_dot,
                                                                    const VectorXd& q_dot) const
    {
        VFIManagerProbe vfi_manager(n_);
        return vfi_manager._compute_environment_to_robot_data(c.vfi_class, robot_pose(q_), J, c.robot_attached_direction,
                                                              c.workspace_pose, c.workspace_attached_direction,
                                                              c.workspace_derivative, c.safe_distance, c.buffer,
                                                              J_dot, q_dot);
    }
};

TEST_F(VFIManagerSecondOrderTest, RPointToPointMatchesReference)
{
    const auto c = static_point_case();
    const auto [J, J_dot] = pose_jacobian_and_derivative(joint_index_, offset_);
    const auto data = compute_environment_to_robot(c, J, J_dot, q_dot_);

    const double reference = second_derivative_along_q_dot([&](const VectorXd& q){ return distance_function(c, q); });
    EXPECT_NEAR(data.Jd_dot_q_dot, reference, 1e-6);
}

TEST_F(VFIManagerSecondOrderTest, RobotToRobotPointMatchesReference)
{
    const auto [J1, J1_dot] = pose_jacobian_and_derivative(joint_index_two_, offset_two_);
    const auto [J2, J2_dot] = pose_jacobian_and_derivative(joint_index_, offset_);
    const DQ x1 = robot_->fkm(q_, joint_index_two_)*offset_two_;

    VFIManagerProbe vfi_manager(n_);
    const auto data = vfi_manager._compute_rpoint_to_rpoint(x1, J1, robot_pose(q_), J2, 0.3, J1_dot, J2_dot, q_dot_);

    const double reference = second_derivative_along_q_dot([&](const VectorXd& q){ return robot_to_robot_squared_distance(q); });
    EXPECT_NEAR(data.Jd_dot_q_dot, reference, 1e-6);
}

TEST_F(VFIManagerSecondOrderTest, FirstOrderDataIsUnchanged)
{
    // Without q_dot, the VFI is first order: Jd_dot_q_dot is zero, and the other fields do not depend on q_dot.
    const auto c = static_point_case();
    const auto [J, J_dot] = pose_jacobian_and_derivative(joint_index_, offset_);
    const auto first_order = compute_environment_to_robot(c, J, MatrixXd(), VectorXd());
    const auto second_order = compute_environment_to_robot(c, J, J_dot, q_dot_);
    EXPECT_EQ(first_order.Jd_dot_q_dot, 0);
    EXPECT_EQ(first_order.Jd, second_order.Jd);
    EXPECT_EQ(first_order.error, second_order.error);
    EXPECT_EQ(first_order.buffer, second_order.buffer);
    EXPECT_EQ(first_order.residual, second_order.residual);
}

TEST_F(VFIManagerSecondOrderTest, RPointToPointRejectsMovingWorkspacePoint)
{
    auto c = static_point_case();
    c.workspace_derivative = 0.1*i_;
    const auto [J, J_dot] = pose_jacobian_and_derivative(joint_index_, offset_);
    EXPECT_THROW(compute_environment_to_robot(c, J, J_dot, q_dot_), std::runtime_error);
}

TEST_F(VFIManagerSecondOrderTest, UnsupportedClassesThrow)
{
    // When a VFI class gets second-order support, remove it from this test and add tests that compare its
    // Jd_dot_q_dot and its inequality with the references, as in RPointToPointMatchesReference and
    // AccelerationLevelRPointToPointMatchesReference.
    const auto [J, J_dot] = pose_jacobian_and_derivative(joint_index_, offset_);
    for (auto c : environment_cases())
    {
        if (c.vfi_class == VFI_CLASS::RPOINT_TO_POINT)
            continue;
        SCOPED_TRACE(c.tag);
        EXPECT_THROW(compute_environment_to_robot(c, J, J_dot, q_dot_), std::runtime_error);
        EXPECT_NO_THROW(compute_environment_to_robot(c, J, MatrixXd(), VectorXd()));

        c.workspace_derivative = DQ(0);
        auto data = environment_build_data(c, DIRECTION::RESTRICTED_ZONE);
        data.vfi_gain = 1.0;
        data.vfi_derivative_gain = 3.0;
        VFI_manager vfi_manager(n_, VFI_Framework::LEVEL::ACCELERATIONS);
        EXPECT_THROW(vfi_manager.add_vfi_constraint(data, 0, robot_, q_, q_dot_, robot_, q_, q_dot_), std::runtime_error);
    }
}

//----------------------Second-order inequalities----------------------------------------

class VFIManagerAccelerationLevelTest : public VFIManagerSecondOrderTest {
protected:
    // The gains satisfy vfi_derivative_gain^2 - 4*vfi_gain > 0 for the vfi_gain of the test cases.
    const double vfi_derivative_gain_ = 3.0;
    static constexpr double b_tolerance_ = 1e-6; // The reference of Jd_dot*q_dot is a second difference.

    // The second-order VFI for a static workspace, with eta_1 = vfi_derivative_gain and eta_2 = vfi_gain:
    //   RESTRICTED_ZONE: -Jd*q_ddot <= eta_2*(error - buffer) + eta_1*Jd*q_dot + Jd_dot*q_dot
    //   SAFE_ZONE:        Jd*q_ddot <= -(eta_2*(error + buffer) + eta_1*Jd*q_dot + Jd_dot*q_dot)
    ReferenceRow second_order_reference_row(const RowVectorXd& Jd,
                                            const double& error,
                                            const double& buffer,
                                            const double& Jd_dot_q_dot,
                                            const double& vfi_gain,
                                            const DIRECTION& direction) const
    {
        const double residual = vfi_derivative_gain_*Jd.dot(q_dot_) + Jd_dot_q_dot;
        if (direction == DIRECTION::RESTRICTED_ZONE)
            return {-Jd, vfi_gain*(error - buffer) + residual};
        return {Jd, -(vfi_gain*(error + buffer) + residual)};
    }
};

TEST_F(VFIManagerAccelerationLevelTest, RPointToPointMatchesReference)
{
    const auto c = static_point_case();
    const auto distance = [&](const VectorXd& q){ return distance_function(c, q); };
    const RowVectorXd Jd = finite_difference_jacobian(distance);
    const double error = distance(q_) - c.safe_distance*c.safe_distance;
    const double Jd_dot_q_dot = second_derivative_along_q_dot(distance);
    for (const auto& direction : directions_)
    {
        SCOPED_TRACE(VFI_Framework::map_vfiDirection_to_string(direction));
        auto data = environment_build_data(c, direction);
        data.vfi_derivative_gain = vfi_derivative_gain_;
        VFI_manager vfi_manager(n_, VFI_Framework::LEVEL::ACCELERATIONS);
        vfi_manager.add_vfi_constraint(data, 0, robot_, q_, q_dot_, robot_, q_, q_dot_);
        expect_single_row(vfi_manager.get_inequality_constraints(),
                          second_order_reference_row(Jd, error, c.buffer*c.buffer, Jd_dot_q_dot, c.vfi_gain, direction),
                          b_tolerance_);
    }
}

TEST_F(VFIManagerAccelerationLevelTest, RobotToRobotPointMatchesReference)
{
    auto data = robot_to_robot_build_data();
    data.vfi_derivative_gain = vfi_derivative_gain_;
    VFI_manager vfi_manager(n_, VFI_Framework::LEVEL::ACCELERATIONS);
    vfi_manager.add_vfi_constraint(data, 0, robot_, q_, q_dot_, robot_, q_, q_dot_);

    // As in the first-order VFI, the direction and the buffer of ROBOT_TO_ROBOT are not used.
    const auto distance = [&](const VectorXd& q){ return robot_to_robot_squared_distance(q); };
    const RowVectorXd Jd = finite_difference_jacobian(distance);
    const double error = distance(q_) - data.safe_distance*data.safe_distance;
    expect_single_row(vfi_manager.get_inequality_constraints(),
                      second_order_reference_row(Jd, error, 0, second_derivative_along_q_dot(distance),
                                                 data.vfi_gain, DIRECTION::RESTRICTED_ZONE),
                      b_tolerance_);
}

TEST_F(VFIManagerAccelerationLevelTest, VelocityLevelIgnoresConfigurationVelocities)
{
    // For LEVEL::VELOCITIES, the overload with q_dot builds the same constraints as the overload without it.
    std::vector<VFI_manager::VFI_BUILD_DATA> build_data = {robot_to_robot_build_data()};
    for (const auto& c : environment_cases())
        build_data.push_back(environment_build_data(c, DIRECTION::SAFE_ZONE));
    for (const auto& data : build_data)
    {
        SCOPED_TRACE(data.tag);
        VFI_manager without_q_dot(n_);
        without_q_dot.add_vfi_constraint(data, 0, robot_, q_, robot_, q_);
        VFI_manager with_q_dot(n_);
        with_q_dot.add_vfi_constraint(data, 0, robot_, q_, q_dot_, robot_, q_, q_dot_);
        const auto [A, b] = without_q_dot.get_inequality_constraints();
        const auto [A_q_dot, b_q_dot] = with_q_dot.get_inequality_constraints();
        EXPECT_EQ(A, A_q_dot);
        EXPECT_EQ(b, b_q_dot);
    }
}

TEST_F(VFIManagerAccelerationLevelTest, FirstOrderMethodsThrow)
{
    VFI_manager vfi_manager(n_, VFI_Framework::LEVEL::ACCELERATIONS);
    auto data = environment_build_data(static_point_case(), DIRECTION::RESTRICTED_ZONE);
    data.vfi_derivative_gain = vfi_derivative_gain_;
    EXPECT_THROW(vfi_manager.add_vfi_constraint(data, 0, robot_, q_, robot_, q_), std::runtime_error);
    EXPECT_THROW(vfi_manager.add_vfi_constraint(data, 0, robot_, q_, VectorXd(), robot_, q_, VectorXd()),
                 std::runtime_error);

    const DQ x = robot_pose(q_);
    const MatrixXd J = haminus8(offset_)*robot_->pose_jacobian(q_, joint_index_);
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
    EXPECT_THROW(vfi_manager.add_vfi_constraint(data.tag, 0, data.direction, data.vfi_class, data.safe_distance,
                                                data.vfi_gain, J, x, k_, data.environment_poses.at(0), k_),
                 std::runtime_error);
#pragma GCC diagnostic pop
    EXPECT_THROW(vfi_manager.add_vfi_rpoint_to_rpoint("R2R", 0, 0.3, 1.0, {J, x}, {J, x}), std::runtime_error);

    vfi_manager.set_configuration_limits({-VectorXd::Ones(n_), VectorXd::Ones(n_)});
    vfi_manager.set_configuration_velocity_limits({-VectorXd::Ones(n_), VectorXd::Ones(n_)});
    EXPECT_THROW(vfi_manager.add_configuration_limits(1.0, q_), std::runtime_error);
    EXPECT_THROW(vfi_manager.add_configuration_velocity_limits(), std::runtime_error);
}

TEST_F(VFIManagerAccelerationLevelTest, RejectsInvalidGains)
{
    // The gains must satisfy vfi_gain > 0, vfi_derivative_gain > 0, and vfi_derivative_gain^2 - 4*vfi_gain > 0.
    const std::vector<std::pair<double, double>> invalid_gains = {
        {1.0, 0.0},     // vfi_derivative_gain is not set
        {1.0, 2.0},     // vfi_derivative_gain^2 - 4*vfi_gain = 0
        {1.0, 1.0},     // vfi_derivative_gain^2 - 4*vfi_gain < 0
        {-1.0, 3.0},    // vfi_gain < 0
        {1.0, -3.0},    // vfi_derivative_gain < 0
    };
    auto data = environment_build_data(static_point_case(), DIRECTION::RESTRICTED_ZONE);
    for (const auto& [vfi_gain, vfi_derivative_gain] : invalid_gains)
    {
        SCOPED_TRACE("vfi_gain = " + std::to_string(vfi_gain) + ", vfi_derivative_gain = " + std::to_string(vfi_derivative_gain));
        data.vfi_gain = vfi_gain;
        data.vfi_derivative_gain = vfi_derivative_gain;
        VFI_manager vfi_manager(n_, VFI_Framework::LEVEL::ACCELERATIONS);
        EXPECT_THROW(vfi_manager.add_vfi_constraint(data, 0, robot_, q_, q_dot_, robot_, q_, q_dot_), std::runtime_error);
    }
    data.vfi_gain = 1.0;
    data.vfi_derivative_gain = 2.1;
    VFI_manager vfi_manager(n_, VFI_Framework::LEVEL::ACCELERATIONS);
    EXPECT_NO_THROW(vfi_manager.add_vfi_constraint(data, 0, robot_, q_, q_dot_, robot_, q_, q_dot_));
}

}
