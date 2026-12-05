/*
#    Copyright (c) 2024-2025 Adorno-Lab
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

#pragma once
#ifdef _WIN32
#include <Eigen/Dense>
#else
#include <eigen3/Eigen/Dense>
#endif

#include <dqrobotics/DQ.h>
#include <dqrobotics/robot_modeling/DQ_Kinematics.h>
#include <dqrobotics/utils/DQ_Geometry.h>
#include <dqrobotics_extensions/robot_constraint_manager/vfi_framework.hpp>
#include <dqrobotics_extensions/robot_constraint_manager/constraints_manager.hpp>
#include <dqrobotics_extensions/robot_constraint_manager/utils.hpp>
#include <memory>
#include <unordered_map>

using namespace Eigen;
using namespace DQ_robotics;

namespace DQ_robotics_extensions  {

class VFI_manager: public VFI_Framework
{
public:

    struct VFI_BUILD_DATA{
        VFI_Framework::VFI_TYPE vfi_type;
        VFI_Framework::VFI_CLASS vfi_class;
        VFI_Framework::DIRECTION direction;
        double safe_distance;
        double buffer;
        double vfi_gain; // proportional gain
        int joint_index_one;
        int joint_index_two;
        int robot_index_one;
        int robot_index_two;
        std::vector<DQ> primitive_offsets_one;
        std::vector<DQ> primitive_offsets_two;
        DQ robot_attached_direction;
        DQ environment_attached_direction;
        DQ workspace_derivative;
        std::vector<DQ> environment_poses;
        std::string tag;
        // The gain that multiplies the time derivative of the distance in second-order VFIs (LEVEL::ACCELERATIONS).
        // In that case, vfi_gain multiplies the distance error. See VFI_manager::_add_vfi_constraint().
        double vfi_derivative_gain = 0;
    };

protected:
    struct VFI_LOG_DATA{
        double distance;
        double square_distance;
        double distance_error;
        double square_distance_error;
        double line_to_line_angle_rad;
        VFI_Framework::VFI_CLASS vfi_class;
    };

    // The geometry of a VFI, which is everything required to assemble its inequality constraint.
    struct VFI_DISTANCE_DATA{
        MatrixXd Jd;        // The distance Jacobian
        double error;       // The distance error, in the units used by the VFI (e.g., square distance)
        double buffer;      // The buffer, in the same units as the error
        double residual;    // The residual
        double Jd_dot_q_dot = 0; // The term Jd_dot*q_dot of second-order VFIs, for a static workspace. Zero for first-order VFIs.
        VFI_LOG_DATA log;
    };

    std::unordered_map<std::string, int> tag_stack_position_list_;
    std::unordered_map<std::string, VFI_LOG_DATA> vfi_parameters_map_;
    void _update_vfi_parameters_map(const std::string& tag,
                                    const int& stack_position,
                                    const VFI_LOG_DATA& vfi_parameters);
    VFI_LOG_DATA _get_data_from_vfi_parameters_map(const std::string tag);

protected:
    int dim_configuration_;
    LEVEL level_;
    std::shared_ptr<DQ_robotics_extensions::ConstraintsManager> constraint_manager_;
    void _add_vfi_constraint(const MatrixXd& Jd,
                             const VectorXd& b,
                             const DIRECTION& direction);

    void _add_vfi_constraint(const MatrixXd& Jd,
                             const double& vfi_gain,
                             const double& error,
                             const double& residual,
                             const DIRECTION& direction,
                             const double& buffer);
        //vfi_gain*(square_error) + residual

    void _add_vfi_constraint(const VFI_DISTANCE_DATA& data,
                             const double& vfi_gain,
                             const double& vfi_derivative_gain,
                             const VectorXd& q_dot,
                             const DIRECTION& direction);

    void _add_vfi_constraint_from_build_data(const VFI_BUILD_DATA& build_data,
                                             const int& stack_position,
                                             const std::shared_ptr<DQ_Kinematics>& robot_1,
                                             const VectorXd &q1,
                                             const VectorXd &q1_dot,
                                             const std::shared_ptr<DQ_Kinematics>& robot_2,
                                             const VectorXd &q2,
                                             const VectorXd &q2_dot);

    void _check_second_order_gains(const std::string& tag,
                                   const double& vfi_gain,
                                   const double& vfi_derivative_gain) const;
    void _throw_if_second_order(const std::string& message) const;

    VFI_DISTANCE_DATA _compute_rpoint_to_point(const DQ& robot_pose,
                                               const MatrixXd& robot_pose_jacobian,
                                               const DQ& workspace_pose,
                                               const DQ& workspace_derivative,
                                               const double& safe_distance,
                                               const double& buffer,
                                               const MatrixXd& robot_pose_jacobian_derivative = MatrixXd(),
                                               const VectorXd& q_dot = VectorXd()) const;

    VFI_DISTANCE_DATA _compute_rpoint_to_plane(const DQ& robot_pose,
                                               const MatrixXd& robot_pose_jacobian,
                                               const DQ& workspace_pose,
                                               const DQ& workspace_attached_direction,
                                               const DQ& workspace_derivative,
                                               const double& safe_distance,
                                               const double& buffer,
                                               const MatrixXd& robot_pose_jacobian_derivative = MatrixXd(),
                                               const VectorXd& q_dot = VectorXd()) const;

    VFI_DISTANCE_DATA _compute_rpoint_to_line(const DQ& robot_pose,
                                              const MatrixXd& robot_pose_jacobian,
                                              const DQ& workspace_pose,
                                              const DQ& workspace_attached_direction,
                                              const DQ& workspace_derivative,
                                              const double& safe_distance,
                                              const double& buffer,
                                              const MatrixXd& robot_pose_jacobian_derivative = MatrixXd(),
                                              const VectorXd& q_dot = VectorXd()) const;

    VFI_DISTANCE_DATA _compute_rline_to_line_angle(const DQ& robot_pose,
                                                   const MatrixXd& robot_pose_jacobian,
                                                   const DQ& robot_attached_direction,
                                                   const DQ& workspace_pose,
                                                   const DQ& workspace_attached_direction,
                                                   const DQ& workspace_derivative,
                                                   const double& safe_distance,
                                                   const double& buffer,
                                                   const MatrixXd& robot_pose_jacobian_derivative = MatrixXd(),
                                                   const VectorXd& q_dot = VectorXd()) const;

    VFI_DISTANCE_DATA _compute_rpoint_to_rpoint(const DQ& robot_pose_one,
                                                const MatrixXd& robot_pose_jacobian_one,
                                                const DQ& robot_pose_two,
                                                const MatrixXd& robot_pose_jacobian_two,
                                                const double& safe_distance,
                                                const MatrixXd& robot_pose_jacobian_derivative_one = MatrixXd(),
                                                const MatrixXd& robot_pose_jacobian_derivative_two = MatrixXd(),
                                                const VectorXd& q_dot = VectorXd()) const;

    VFI_DISTANCE_DATA _compute_environment_to_robot_data(const VFI_CLASS& vfi_class,
                                                         const DQ& robot_pose,
                                                         const MatrixXd& robot_pose_jacobian,
                                                         const DQ& robot_attached_direction,
                                                         const DQ& workspace_pose,
                                                         const DQ& workspace_attached_direction,
                                                         const DQ& workspace_derivative,
                                                         const double& safe_distance,
                                                         const double& buffer,
                                                         const MatrixXd& robot_pose_jacobian_derivative = MatrixXd(),
                                                         const VectorXd& q_dot = VectorXd()) const;

    VectorXd q_dot_min_ = VectorXd::Zero(0);
    VectorXd q_dot_max_ = VectorXd::Zero(0);
    VectorXd q_min_ = VectorXd::Zero(0);
    VectorXd q_max_ = VectorXd::Zero(0);
    MatrixXd I_;


    void _check_vector_initialization(const VectorXd& q, const std::string &msg);
    std::tuple<DQ, MatrixXd> _get_robot_pose_and_pose_jacobian(const std::shared_ptr<DQ_Kinematics>& robot,
                                                               const VectorXd &q,
                                                               const int& index,
                                                               const DQ& offset);
    MatrixXd _get_robot_pose_jacobian_derivative(const std::shared_ptr<DQ_Kinematics>& robot,
                                                 const VectorXd &q,
                                                 const VectorXd &q_dot,
                                                 const int& index,
                                                 const DQ& offset);

public:
    VFI_manager()=delete;
    VFI_manager(const int& dim_configuration,
                const LEVEL& level = LEVEL::VELOCITIES);

    void add_vfi_constraint(const VFI_BUILD_DATA& build_data,
                            const int& stack_position,
                            const std::shared_ptr<DQ_Kinematics>& robot_1,
                            const VectorXd &q1,
                            const std::shared_ptr<DQ_Kinematics>& robot_2,
                            const VectorXd &q2);

    void add_vfi_constraint(const VFI_BUILD_DATA& build_data,
                            const int& stack_position,
                            const std::shared_ptr<DQ_Kinematics>& robot_1,
                            const VectorXd &q1,
                            const VectorXd &q1_dot,
                            const std::shared_ptr<DQ_Kinematics>& robot_2,
                            const VectorXd &q2,
                            const VectorXd &q2_dot);

    [[deprecated]]
    void add_vfi_constraint(const std::string& tag,
                            const int& stack_position,
                            const DIRECTION& direction,
                            const VFI_CLASS& vfi_class,
                            const double& safe_distance,
                            const double& vfi_gain,
                            const MatrixXd &robot_pose_jacobian,
                            const DQ& robot_pose,
                            const DQ& robot_attached_direction,
                            const DQ& workspace_pose,
                            const DQ& workspace_attached_direction,
                            const DQ& workspace_derivative = DQ(0));




    void add_vfi_rpoint_to_rpoint(const std::string& tag,
                                  const int& stack_position,
                                  const double& safe_distance,
                                  const double& vfi_gain,
                                  const std::tuple<MatrixXd, DQ>& robot_pose_jacobian_and_pose_one,
                                  const std::tuple<MatrixXd, DQ>& robot_pose_jacobian_and_pose_two);

    void set_configuration_limits(const std::tuple<VectorXd, VectorXd>& configuration_limits);
    void set_configuration_velocity_limits(const std::tuple<VectorXd, VectorXd> &configuration_velocity_limits);

    std::tuple<VectorXd, VectorXd> get_configuration_limits() const;
    std::tuple<VectorXd, VectorXd> get_configuration_velocity_limits() const;


    void add_configuration_limits(const double& gain, const VectorXd& configuration);
    void add_configuration_velocity_limits();

    void add_inequality_constraint(const MatrixXd& A, const VectorXd& b);
    std::tuple<MatrixXd, VectorXd> get_inequality_constraints();

    double get_vfi_distance_error(const std::string& tag);
    double get_line_to_line_angle(const std::string& tag);


    std::tuple<double, double, double, double, double, std::string> get_vfi_log_data(const std::string& tag);




};
}

