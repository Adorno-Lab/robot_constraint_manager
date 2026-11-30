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

#include <dqrobotics_extensions/robot_constraint_manager/vfi_manager.hpp>
#include <cmath>

namespace DQ_robotics_extensions  {


/**
 * @brief VFI_manager::VFI_manager constructor of the class.
 * @param dim_configuration The dimension of the configuration space
 * @param level The desired level. Use VELOCITIES for first order kinematics, or
                                   ACCELERATIONS for second order kinematics.
 */
VFI_manager::VFI_manager(const int &dim_configuration,
                         const LEVEL &level)
    :dim_configuration_(dim_configuration),level_(level)
{
    constraint_manager_ = std::make_shared<DQ_robotics_extensions::ConstraintsManager>(dim_configuration_);
    I_ = MatrixXd::Identity(dim_configuration_, dim_configuration_);
}

/**
 * @brief VFI_manager::_update_map
 * @param tag
 * @param stack_position
 * @param vfi_parameters
 */
void VFI_manager::_update_vfi_parameters_map(const std::string &tag,
                                             const int &stack_position,
                                             const VFI_LOG_DATA &vfi_parameters)
{
    auto search = vfi_parameters_map_.find(tag);
    if (search != vfi_parameters_map_.end())
    { // tag found in map. Updated the map.
        int expected_stack_position = tag_stack_position_list_.at(tag);
        if (stack_position != expected_stack_position)
            throw std::runtime_error("VFI_manager:: The TAG=\""+tag+"\" is duplicated? Check your config file.");
        vfi_parameters_map_.at(tag) = vfi_parameters;
    }
    else
    {   // tag not found in map. Add to the map
        vfi_parameters_map_.try_emplace(tag, vfi_parameters);
        // Added to the vector list to keep control if the tag is
        // used by mistake more than one time.
        tag_stack_position_list_.try_emplace(tag, stack_position);
    }
}

/**
 * @brief VFI_manager::_get_data_from_vfi_parameters_map
 * @param tag
 * @return
 */
VFI_manager::VFI_LOG_DATA VFI_manager::_get_data_from_vfi_parameters_map(const std::string tag)
{
    try {
        return vfi_parameters_map_.at(tag);
    } catch (const std::runtime_error& e) {
        std::cerr<<e.what()<<std::endl;
        throw std::runtime_error("VFI TAG not found!");
    }

}

/**
 * @brief VFI_manager::_add_vfi_constraint adds the inequality constraint in the stack
 * @param Jd The distance Jacobian
 * @param b  The vector term in the vfi inequality. For instance b = vfi_gain*(error) + residual
 * @param direction Use KEEP_ROBOT_OUTSIDE, or  KEEP_ROBOT_INSIDE to define the VFI behaviour.
 */
void VFI_manager::_add_vfi_constraint(const MatrixXd &Jd, const VectorXd &b, const DIRECTION &direction)
{
    if(direction == DIRECTION::RESTRICTED_ZONE) //KEEP_ROBOT_OUTSIDE
        constraint_manager_->add_inequality_constraint(-Jd, b);
    else //SAFE_ZONE        //KEEP_ROBOT_INSIDE
        constraint_manager_->add_inequality_constraint(Jd, -b);
}

/**
 * @brief VFI_manager::_add_vfi_constraint the inequality constraint in the stack
 *
 *              The buffer and the slack variable are based on
 *              S. J. Derwent, D., Watson, S., & Adorno, B. V. (2025).
 *              Multi-contact Posture Generation using Vector Field Inequalities.
 *              In Towards Autonomous Robotic Systems: 26th Annual Conference, TAROS 2025, York, UK,
 *              August 20–22, 2025, Proceedings (Lecture Notes in Computer Science).
 *              Springer Nature. https://doi.org/10.1007/978-3-032-01486-3_10
 * @param Jd The distance Jacobian
 * @param vfi_gain The proportional gain
 * @param error The distance error or square distance error
 * @param residual The residual
 * @param direction Use RESTRICTED_ZONE, or  SAFE_ZONE to define the VFI behaviour.
 * @param buffer The buffer distance
 */
void VFI_manager::_add_vfi_constraint(const MatrixXd& Jd,
                                      const double& vfi_gain,
                                      const double& error,
                                      const double& residual,
                                      const DIRECTION& direction,
                                      const double& buffer)
{
    const double& nd = vfi_gain; // Aliasing
    if(direction == DIRECTION::RESTRICTED_ZONE) //KEEP_ROBOT_OUTSIDE
    {
        VectorXd b = DQ_robotics_extensions::CVectorXd({nd*(error-buffer) + residual});
        constraint_manager_->add_inequality_constraint(-Jd, b);
    }
    else //SAFE_ZONE        //KEEP_ROBOT_INSIDE
    {
        VectorXd b = DQ_robotics_extensions::CVectorXd({vfi_gain*(error+buffer) + residual});
        constraint_manager_->add_inequality_constraint(Jd, -b);
    }
}

/**
 * @brief VFI_manager::_add_vfi_constraint adds the inequality constraint of a VFI in the stack. This is the only
 *              place where the inequality is assembled from the geometry of the VFI.
 *
 *              For LEVEL::VELOCITIES, the first-order VFI is
 *                  RESTRICTED_ZONE: -Jd*q_dot <= vfi_gain*(error - buffer) + residual
 *                  SAFE_ZONE:        Jd*q_dot <= -(vfi_gain*(error + buffer) + residual)
 *
 *              For LEVEL::ACCELERATIONS, the second-order VFI for a static workspace is
 *                  RESTRICTED_ZONE: -Jd*q_ddot <= vfi_gain*(error - buffer) + vfi_derivative_gain*Jd*q_dot + Jd_dot*q_dot
 *                  SAFE_ZONE:        Jd*q_ddot <= -(vfi_gain*(error + buffer) + vfi_derivative_gain*Jd*q_dot + Jd_dot*q_dot)
 *              which corresponds to Eq. (6) and (7) of
 *              J. J. Quiroz-Omaña and B. V. Adorno,
 *              Whole-Body Control With (Self) Collision Avoidance Using Vector Field Inequalities,
 *              in IEEE Robotics and Automation Letters, vol. 4, no. 4, pp. 4048-4053, Oct. 2019, doi: 10.1109/LRA.2019.2928783,
 *              with eta_1 = vfi_derivative_gain and eta_2 = vfi_gain.
 *
 * @param data The geometry of the VFI. For instance, the output of _compute_environment_to_robot_data().
 * @param vfi_gain The gain of the distance error.
 * @param vfi_derivative_gain The gain of the time derivative of the distance. Used by second-order VFIs only.
 * @param q_dot The configuration velocities. Used by second-order VFIs only.
 * @param direction Use RESTRICTED_ZONE, or  SAFE_ZONE to define the VFI behaviour.
 */
void VFI_manager::_add_vfi_constraint(const VFI_DISTANCE_DATA &data,
                                      const double &vfi_gain,
                                      const double &vfi_derivative_gain,
                                      const VectorXd &q_dot,
                                      const DIRECTION &direction)
{
    if (level_ == LEVEL::VELOCITIES)
    {
        _add_vfi_constraint(data.Jd, vfi_gain, data.error, data.residual, direction, data.buffer);
        return;
    }
    const double second_order_residual = vfi_derivative_gain*(data.Jd*q_dot).value() + data.Jd_dot_q_dot;
    _add_vfi_constraint(data.Jd, vfi_gain, data.error, second_order_residual, direction, data.buffer);
}

/**
 * @brief VFI_manager::_check_second_order_gains throws an exception if the gains of a second-order VFI do not
 *              satisfy the conditions of Lemma 1 of
 *              J. J. Quiroz-Omaña and B. V. Adorno,
 *              Whole-Body Control With (Self) Collision Avoidance Using Vector Field Inequalities,
 *              in IEEE Robotics and Automation Letters, vol. 4, no. 4, pp. 4048-4053, Oct. 2019, doi: 10.1109/LRA.2019.2928783.
 *              That is, eta_1 > 0, eta_2 > 0, and eta_1^2 - 4*eta_2 > 0, where eta_1 = vfi_derivative_gain and eta_2 = vfi_gain.
 * @param tag The tag of the constraint.
 * @param vfi_gain The gain of the distance error.
 * @param vfi_derivative_gain The gain of the time derivative of the distance.
 */
void VFI_manager::_check_second_order_gains(const std::string &tag,
                                            const double &vfi_gain,
                                            const double &vfi_derivative_gain) const
{
    if (!(vfi_gain > 0 && vfi_derivative_gain > 0 && vfi_derivative_gain*vfi_derivative_gain - 4*vfi_gain > 0))
        throw std::runtime_error("VFI_manager: The gains of the second-order VFI TAG=\"" + tag + "\" must satisfy "
                                 "vfi_gain > 0, vfi_derivative_gain > 0, and vfi_derivative_gain^2 - 4*vfi_gain > 0. "
                                 "However, vfi_gain = " + std::to_string(vfi_gain) +
                                 " and vfi_derivative_gain = " + std::to_string(vfi_derivative_gain) + ".");
}

/**
 * @brief VFI_manager::_throw_if_second_order throws an exception with a custom message if the level is ACCELERATIONS.
 *              It is used by the methods that build first-order constraints only.
 * @param message The custom message to be displayed.
 */
void VFI_manager::_throw_if_second_order(const std::string &message) const
{
    if (level_ == LEVEL::ACCELERATIONS)
        throw std::runtime_error(message);
}

/**
 * @brief VFI_manager::_check_vector_initialization throws an exception with a custom message if
 *                     the given vector is not initialized.
 * @param q The vector to be checked.
 * @param msg The custom message to be displayed.
 */
void VFI_manager::_check_vector_initialization(const VectorXd &q, const std::string &msg)
{
    if (q.size() == 0)
        throw std::runtime_error(msg);
}

/**
 * @brief VFI_manager::add_vfi_joint_position_constraints adds configuration limits using the
 *                     inequality constraints (10) defined in
 *                     Adaptive Constrained Kinematic Control using Partial or Complete Task-Space Measurements.
 *                     Marinho, M. M. & Adorno, B. V.
 *                     IEEE Transactions on Robotics (T-RO),
 *                     38(6):3498–3513, December, 2022. Presented at ICRA'23.
 *
 * @param gain
 * @param configuration
 * @note Kept for backward compatibility with LEVEL::VELOCITIES. The joint limits are expected to be handled by
 *       the controller. They are not supported for LEVEL::ACCELERATIONS.
 */
void VFI_manager::add_configuration_limits(const double &gain, const VectorXd &configuration)
{
    _throw_if_second_order("VFI_manager::add_configuration_limits: The configuration limits are not supported for "
                           "LEVEL::ACCELERATIONS. They are kept only for backward compatibility with LEVEL::VELOCITIES.");
    _check_vector_initialization(q_min_, std::string("The configuration limits were not defined."));
    _check_vector_initialization(q_max_, std::string("The configuration limits were not defined."));
    constraint_manager_->add_inequality_constraint(-I_,   gain*(configuration - q_min_));
    constraint_manager_->add_inequality_constraint( I_,  -gain*(configuration - q_max_));

}

/**
 * @brief VFI_manager::add_configuration_velocity_limits adds the configuration velocity limits using the
 *                     inequality constraints (7) defined in
 *                     Adaptive Constrained Kinematic Control using Partial or Complete Task-Space Measurements.
 *                     Marinho, M. M. & Adorno, B. V.
 *                     IEEE Transactions on Robotics (T-RO),
 *                     38(6):3498–3513, December, 2022. Presented at ICRA'23.
 * @note Kept for backward compatibility with LEVEL::VELOCITIES. The joint limits are expected to be handled by
 *       the controller. They are not supported for LEVEL::ACCELERATIONS.
 */
void VFI_manager::add_configuration_velocity_limits()
{
    _throw_if_second_order("VFI_manager::add_configuration_velocity_limits: The configuration velocity limits are not "
                           "supported for LEVEL::ACCELERATIONS. They are kept only for backward compatibility with LEVEL::VELOCITIES.");
    _check_vector_initialization(q_dot_min_, std::string("The joint velocity limits were not defined."));
    constraint_manager_->add_inequality_constraint(-I_, -q_dot_min_);
    constraint_manager_->add_inequality_constraint( I_,  q_dot_max_);
}

/**
 * @brief VFI_manager::add_inequality_constraint
 * @param A
 * @param b
 */
void VFI_manager::add_inequality_constraint(const MatrixXd &A, const VectorXd &b)
{
    constraint_manager_->add_inequality_constraint(A,b);
}


/**
 * @brief VFI_manager::_compute_rpoint_to_point computes the geometry of the VFI between a point attached
 *              to the robot and a workspace point. The VFI uses the square distance.
 * @param robot_pose The pose of the frame attached to the robot point.
 * @param robot_pose_jacobian The pose Jacobian of robot_pose.
 * @param workspace_pose The pose of the workspace point.
 * @param workspace_derivative The time derivative of the workspace point.
 * @param safe_distance The safe distance.
 * @param buffer The buffer distance.
 * @param robot_pose_jacobian_derivative The time derivative of robot_pose_jacobian. Used by second-order VFIs only.
 * @param q_dot The configuration velocities. If empty, the VFI is first order and Jd_dot_q_dot is zero.
 * @return The geometry of the VFI. The error and the buffer are square distances.
 */
VFI_manager::VFI_DISTANCE_DATA VFI_manager::_compute_rpoint_to_point(const DQ &robot_pose,
                                                                     const MatrixXd &robot_pose_jacobian,
                                                                     const DQ &workspace_pose,
                                                                     const DQ &workspace_derivative,
                                                                     const double &safe_distance,
                                                                     const double &buffer,
                                                                     const MatrixXd &robot_pose_jacobian_derivative,
                                                                     const VectorXd &q_dot) const
{
    const double square_safe_distance = pow(safe_distance, 2);
    const DQ p = robot_pose.translation();
    const DQ p_ = workspace_pose.translation();
    const MatrixXd Jt     = DQ_Kinematics::translation_jacobian(robot_pose_jacobian, robot_pose);
    const double square_d = DQ_Geometry::point_to_point_squared_distance(p, p_);
    const double square_error = square_d- square_safe_distance;

    VFI_DISTANCE_DATA data;
    data.Jd       = DQ_Kinematics::point_to_point_distance_jacobian(Jt, p, p_);
    data.error    = square_error;
    data.buffer   = pow(buffer, 2);
    data.residual = DQ_Kinematics::point_to_point_residual(p, p_, workspace_derivative);
    if (q_dot.size() > 0)
    {
        // Second-order VFI. For a static workspace point, the second derivative of D = ||t - p||^2 is
        // D_ddot = Jd*q_ddot + Jd_dot*q_dot, where Jd_dot*q_dot = 2*||Jt*q_dot||^2 + 2*<t - p, Jt_dot*q_dot>.
        if (workspace_derivative != DQ(0))
            throw std::runtime_error("VFI_manager: Second-order RPOINT_TO_POINT VFIs require a static workspace point.");
        const MatrixXd Jt_dot = DQ_Kinematics::translation_jacobian_derivative(robot_pose_jacobian,
                                                                               robot_pose_jacobian_derivative,
                                                                               robot_pose, q_dot);
        data.Jd_dot_q_dot = 2*(Jt*q_dot).squaredNorm() + 2*vec4(p - p_).dot(Jt_dot*q_dot);
    }
    //#############-log data-###############
    const double d = std::sqrt(square_d);
    data.log.vfi_class = VFI_CLASS::RPOINT_TO_POINT;
    data.log.distance = d;
    data.log.square_distance = square_d;
    data.log.distance_error = d-safe_distance;
    data.log.square_distance_error = square_error;
    data.log.line_to_line_angle_rad = -1;
    //######################################
    return data;
}

/**
 * @brief VFI_manager::_compute_rpoint_to_plane computes the geometry of the VFI between a point attached
 *              to the robot and a workspace plane.
 * @param robot_pose The pose of the frame attached to the robot point.
 * @param robot_pose_jacobian The pose Jacobian of robot_pose.
 * @param workspace_pose The pose of the frame attached to the workspace plane.
 * @param workspace_attached_direction The normal of the plane, expressed in the frame of workspace_pose.
 * @param workspace_derivative The time derivative of the workspace plane.
 * @param safe_distance The safe distance.
 * @param buffer The buffer distance.
 * @param robot_pose_jacobian_derivative The time derivative of robot_pose_jacobian. Used by second-order VFIs only.
 * @param q_dot The configuration velocities. If empty, the VFI is first order. Second-order VFIs are not supported yet.
 * @return The geometry of the VFI.
 */
VFI_manager::VFI_DISTANCE_DATA VFI_manager::_compute_rpoint_to_plane(const DQ &robot_pose,
                                                                     const MatrixXd &robot_pose_jacobian,
                                                                     const DQ &workspace_pose,
                                                                     const DQ &workspace_attached_direction,
                                                                     const DQ &workspace_derivative,
                                                                     const double &safe_distance,
                                                                     const double &buffer,
                                                                     [[maybe_unused]] const MatrixXd &robot_pose_jacobian_derivative,
                                                                     const VectorXd &q_dot) const
{
    // Second-order VFIs (LEVEL::ACCELERATIONS) are not supported yet. To add them, compute data.Jd_dot_q_dot
    // from robot_pose_jacobian_derivative and q_dot, as in _compute_rpoint_to_point(), and remove this check
    // and the [[maybe_unused]] of robot_pose_jacobian_derivative.
    if (q_dot.size() > 0)
        throw std::runtime_error("VFI_manager: Second-order RPOINT_TO_PLANE VFIs are not supported yet.");
    const DQ p = robot_pose.translation();
    const DQ& x_ = workspace_pose;
    const DQ plane_normal = x_.P()*workspace_attached_direction*x_.P().conj();
    const DQ plane_point =  x_.translation();
    const DQ workspace_plane  = plane_normal + E_*dot(plane_point, plane_normal);
    const MatrixXd Jt     =  DQ_Kinematics::translation_jacobian(robot_pose_jacobian, robot_pose);
    const double d = DQ_Geometry::point_to_plane_distance(p, workspace_plane);
    const double error = d - safe_distance;

    VFI_DISTANCE_DATA data;
    data.Jd       = DQ_Kinematics::point_to_plane_distance_jacobian(Jt, p, workspace_plane);
    data.error    = error;
    data.buffer   = buffer;
    data.residual = DQ_Kinematics::point_to_plane_residual(p, workspace_derivative);
    //#############-log data-###############
    data.log.vfi_class = VFI_CLASS::RPOINT_TO_PLANE;
    data.log.distance = d;
    data.log.square_distance = d*d;
    data.log.distance_error = error;
    data.log.square_distance_error = -1;
    data.log.line_to_line_angle_rad = -1;
    //######################################
    return data;
}

/**
 * @brief VFI_manager::_compute_rpoint_to_line computes the geometry of the VFI between a point attached
 *              to the robot and a workspace line. The VFI uses the square distance.
 * @param robot_pose The pose of the frame attached to the robot point.
 * @param robot_pose_jacobian The pose Jacobian of robot_pose.
 * @param workspace_pose The pose of the frame attached to the workspace line.
 * @param workspace_attached_direction The direction of the line, expressed in the frame of workspace_pose.
 * @param workspace_derivative The time derivative of the workspace line.
 * @param safe_distance The safe distance.
 * @param buffer The buffer distance.
 * @param robot_pose_jacobian_derivative The time derivative of robot_pose_jacobian. Used by second-order VFIs only.
 * @param q_dot The configuration velocities. If empty, the VFI is first order. Second-order VFIs are not supported yet.
 * @return The geometry of the VFI. The error and the buffer are square distances.
 */
VFI_manager::VFI_DISTANCE_DATA VFI_manager::_compute_rpoint_to_line(const DQ &robot_pose,
                                                                    const MatrixXd &robot_pose_jacobian,
                                                                    const DQ &workspace_pose,
                                                                    const DQ &workspace_attached_direction,
                                                                    const DQ &workspace_derivative,
                                                                    const double &safe_distance,
                                                                    const double &buffer,
                                                                    [[maybe_unused]] const MatrixXd &robot_pose_jacobian_derivative,
                                                                    const VectorXd &q_dot) const
{
    // Second-order VFIs (LEVEL::ACCELERATIONS) are not supported yet. To add them, compute data.Jd_dot_q_dot
    // from robot_pose_jacobian_derivative and q_dot, as in _compute_rpoint_to_point(), and remove this check
    // and the [[maybe_unused]] of robot_pose_jacobian_derivative.
    if (q_dot.size() > 0)
        throw std::runtime_error("VFI_manager: Second-order RPOINT_TO_LINE VFIs are not supported yet.");
    const DQ& x= workspace_pose;
    const DQ l_= (x.P())*workspace_attached_direction*(x.P().conj());
    const DQ p_= x.translation();
    const DQ workspace_line = l_ + E_*cross(p_, l_);
    const double square_safe_distance = pow(safe_distance, 2);
    const DQ p = robot_pose.translation();
    const MatrixXd Jt =  DQ_Kinematics::translation_jacobian(robot_pose_jacobian, robot_pose);
    const double square_d = DQ_Geometry::point_to_line_squared_distance(p, workspace_line);
    const double square_error = square_d - square_safe_distance;

    VFI_DISTANCE_DATA data;
    data.Jd       = DQ_Kinematics::point_to_line_distance_jacobian(Jt, p, workspace_line);
    data.error    = square_error;
    data.buffer   = pow(buffer, 2);
    data.residual = DQ_Kinematics::point_to_line_residual(p, workspace_line, workspace_derivative);
    //#############-log data-###############
    const double d = std::sqrt(square_d);
    data.log.vfi_class = VFI_CLASS::RPOINT_TO_POINT; // As in the previous implementation, this class is logged as RPOINT_TO_POINT.
    data.log.distance = d;
    data.log.square_distance = square_d;
    data.log.distance_error = d-safe_distance;
    data.log.square_distance_error = square_error;
    data.log.line_to_line_angle_rad = -1;
    //######################################
    return data;
}

/**
 * @brief VFI_manager::_compute_rline_to_line_angle computes the geometry of the VFI that constrains the angle
 *              between a line attached to the robot and a workspace line. This is an implementation of the Cone primitive in
 *              J. J. Quiroz-Omaña and B. V. Adorno,
 *              Whole-Body Control With (Self) Collision Avoidance Using Vector Field Inequalities,
 *              in IEEE Robotics and Automation Letters, vol. 4, no. 4, pp. 4048-4053, Oct. 2019, doi: 10.1109/LRA.2019.2928783.
 * @param robot_pose The pose of the frame attached to the robot line.
 * @param robot_pose_jacobian The pose Jacobian of robot_pose.
 * @param robot_attached_direction The direction of the robot line, expressed in the frame of robot_pose.
 * @param workspace_pose The pose of the frame attached to the workspace line.
 * @param workspace_attached_direction The direction of the workspace line, expressed in the frame of workspace_pose.
 * @param workspace_derivative The time derivative of the workspace line.
 * @param safe_distance The safe angle in degrees.
 * @param buffer The buffer angle in degrees.
 * @param robot_pose_jacobian_derivative The time derivative of robot_pose_jacobian. Used by second-order VFIs only.
 * @param q_dot The configuration velocities. If empty, the VFI is first order. Second-order VFIs are not supported yet.
 * @return The geometry of the VFI. The error and the buffer are expressed with f(phi) = 2-2*cos(phi).
 */
VFI_manager::VFI_DISTANCE_DATA VFI_manager::_compute_rline_to_line_angle(const DQ &robot_pose,
                                                                         const MatrixXd &robot_pose_jacobian,
                                                                         const DQ &robot_attached_direction,
                                                                         const DQ &workspace_pose,
                                                                         const DQ &workspace_attached_direction,
                                                                         const DQ &workspace_derivative,
                                                                         const double &safe_distance,
                                                                         const double &buffer,
                                                                         [[maybe_unused]] const MatrixXd &robot_pose_jacobian_derivative,
                                                                         const VectorXd &q_dot) const
{
    // Second-order VFIs (LEVEL::ACCELERATIONS) are not supported yet. To add them, compute data.Jd_dot_q_dot
    // from robot_pose_jacobian_derivative and q_dot, as in _compute_rpoint_to_point(), and remove this check
    // and the [[maybe_unused]] of robot_pose_jacobian_derivative.
    if (q_dot.size() > 0)
        throw std::runtime_error("VFI_manager: Second-order RLINE_TO_LINE_ANGLE VFIs are not supported yet.");
    const DQ workspace_line = (workspace_pose.P())*workspace_attached_direction*(workspace_pose.P().conj());
    const double safe_angle = safe_distance*(pi/180);  //Convert to radians
    const double buffer_angle = buffer*(pi/180);  //Convert to radians
    const DQ& robot_line_direction = robot_attached_direction;
    const MatrixXd Jl = DQ_Kinematics::line_jacobian(robot_pose_jacobian, robot_pose,robot_line_direction);
    const DQ r = robot_pose.P();
    const DQ robot_line = r*(robot_line_direction)*r.conj();
    const double fsafe   = 2-2*cos(safe_angle);
    // Not DQ_Geometry::line_to_line_angle(): its acos has no clamp, so it gives NaN when the lines coincide.
    const double phi = std::atan2(vec4(cross(robot_line, workspace_line)).norm(),
                                  static_cast<double>(dot(robot_line, workspace_line)));
    const double f = vec4(robot_line - workspace_line).squaredNorm();   // = 2 - 2 cos(phi), without acos
    const double ferror = f-fsafe;

    VFI_DISTANCE_DATA data;
    data.Jd       = DQ_Kinematics::line_to_line_angle_jacobian(Jl,robot_line,workspace_line);
    data.error    = ferror;
    data.buffer   = 2-2*cos(buffer_angle);
    data.residual = DQ_Kinematics::line_to_line_angle_residual(robot_line,workspace_line,workspace_derivative);
    //#############-log data-###############
    data.log.vfi_class = VFI_CLASS::RLINE_TO_LINE_ANGLE;
    data.log.distance = f;
    data.log.square_distance = -1;
    data.log.distance_error = ferror;
    data.log.square_distance_error = -1;
    data.log.line_to_line_angle_rad = phi;
    //######################################
    return data;
}

/**
 * @brief VFI_manager::_compute_rpoint_to_rpoint computes the geometry of the VFI between two points attached
 *              to the robot. The VFI uses the square distance, and it does not use a buffer.
 * @param robot_pose_one The pose of the frame attached to the first robot point.
 * @param robot_pose_jacobian_one The pose Jacobian of robot_pose_one.
 * @param robot_pose_two The pose of the frame attached to the second robot point.
 * @param robot_pose_jacobian_two The pose Jacobian of robot_pose_two.
 * @param safe_distance The safe distance.
 * @param robot_pose_jacobian_derivative_one The time derivative of robot_pose_jacobian_one. Used by second-order VFIs only.
 * @param robot_pose_jacobian_derivative_two The time derivative of robot_pose_jacobian_two. Used by second-order VFIs only.
 * @param q_dot The configuration velocities. If empty, the VFI is first order and Jd_dot_q_dot is zero.
 * @return The geometry of the VFI. The error is a square distance.
 */
VFI_manager::VFI_DISTANCE_DATA VFI_manager::_compute_rpoint_to_rpoint(const DQ &robot_pose_one,
                                                                      const MatrixXd &robot_pose_jacobian_one,
                                                                      const DQ &robot_pose_two,
                                                                      const MatrixXd &robot_pose_jacobian_two,
                                                                      const double &safe_distance,
                                                                      const MatrixXd &robot_pose_jacobian_derivative_one,
                                                                      const MatrixXd &robot_pose_jacobian_derivative_two,
                                                                      const VectorXd &q_dot) const
{
    const double square_safe_distance = pow(safe_distance, 2);
    const DQ& x1 = robot_pose_one;
    const DQ& x2 = robot_pose_two;
    const MatrixXd& J1 = robot_pose_jacobian_one;
    const MatrixXd& J2 = robot_pose_jacobian_two;
    const DQ t1 = x1.translation();
    const DQ t2 = x2.translation();
    const MatrixXd Jt1 = DQ_robotics_extensions::Numpy::resize(DQ_Kinematics::translation_jacobian(J1, x1), 4, dim_configuration_);
    const MatrixXd Jt2 = DQ_robotics_extensions::Numpy::resize(DQ_Kinematics::translation_jacobian(J2, x2), 4, dim_configuration_);
    const double square_d = DQ_Geometry::point_to_point_squared_distance(t1, t2);
    const double square_error = square_d- square_safe_distance;

    VFI_DISTANCE_DATA data;
    data.Jd       = 2*vec4(x1.translation()-x2.translation()).transpose()*(Jt1-Jt2);
    data.error    = square_error;
    data.buffer   = 0;
    data.residual = 0;
    if (q_dot.size() > 0)
    {
        // Second-order VFI. The second derivative of D = ||t1 - t2||^2 is D_ddot = Jd*q_ddot + Jd_dot*q_dot, where
        // Jd_dot*q_dot = 2*||(Jt1 - Jt2)*q_dot||^2 + 2*<t1 - t2, (Jt1_dot - Jt2_dot)*q_dot>.
        const MatrixXd J1_ = DQ_robotics_extensions::Numpy::resize(J1, 8, dim_configuration_);
        const MatrixXd J2_ = DQ_robotics_extensions::Numpy::resize(J2, 8, dim_configuration_);
        const MatrixXd J1_dot = DQ_robotics_extensions::Numpy::resize(robot_pose_jacobian_derivative_one, 8, dim_configuration_);
        const MatrixXd J2_dot = DQ_robotics_extensions::Numpy::resize(robot_pose_jacobian_derivative_two, 8, dim_configuration_);
        const MatrixXd Jt1_dot = DQ_Kinematics::translation_jacobian_derivative(J1_, J1_dot, x1, q_dot);
        const MatrixXd Jt2_dot = DQ_Kinematics::translation_jacobian_derivative(J2_, J2_dot, x2, q_dot);
        data.Jd_dot_q_dot = 2*((Jt1 - Jt2)*q_dot).squaredNorm() + 2*vec4(t1 - t2).dot((Jt1_dot - Jt2_dot)*q_dot);
    }
    //#############-log data-###############
    const double d = std::sqrt(square_d);
    data.log.vfi_class = VFI_CLASS::RPOINT_TO_POINT;
    data.log.distance = d;
    data.log.square_distance = square_d;
    data.log.distance_error = d-safe_distance;
    data.log.square_distance_error = square_error;
    data.log.line_to_line_angle_rad = -1;
    //######################################
    return data;
}

/**
 * @brief VFI_manager::_compute_environment_to_robot_data computes the geometry of a VFI between a primitive
 *              attached to the robot and a workspace primitive.
 * @param vfi_class The VFI class.
 * @param robot_pose The pose of the frame attached to the robot primitive.
 * @param robot_pose_jacobian The pose Jacobian of robot_pose.
 * @param robot_attached_direction The attached direction of the robot primitive.
 * @param workspace_pose The pose of the workspace primitive.
 * @param workspace_attached_direction The attached direction of the workspace primitive.
 * @param workspace_derivative The time derivative of the workspace primitive.
 * @param safe_distance The safe distance (in degrees for RLINE_TO_LINE_ANGLE).
 * @param buffer The buffer (in degrees for RLINE_TO_LINE_ANGLE).
 * @param robot_pose_jacobian_derivative The time derivative of robot_pose_jacobian. Used by second-order VFIs only.
 * @param q_dot The configuration velocities. If empty, the VFI is first order.
 * @return The geometry of the VFI.
 */
VFI_manager::VFI_DISTANCE_DATA VFI_manager::_compute_environment_to_robot_data(const VFI_CLASS &vfi_class,
                                                                               const DQ &robot_pose,
                                                                               const MatrixXd &robot_pose_jacobian,
                                                                               const DQ &robot_attached_direction,
                                                                               const DQ &workspace_pose,
                                                                               const DQ &workspace_attached_direction,
                                                                               const DQ &workspace_derivative,
                                                                               const double &safe_distance,
                                                                               const double &buffer,
                                                                               const MatrixXd &robot_pose_jacobian_derivative,
                                                                               const VectorXd &q_dot) const
{
    switch(vfi_class)
    {
    case VFI_CLASS::RPOINT_TO_POINT:
        return _compute_rpoint_to_point(robot_pose, robot_pose_jacobian,
                                        workspace_pose, workspace_derivative,
                                        safe_distance, buffer,
                                        robot_pose_jacobian_derivative, q_dot);
    case VFI_CLASS::RPOINT_TO_PLANE:
        return _compute_rpoint_to_plane(robot_pose, robot_pose_jacobian,
                                        workspace_pose, workspace_attached_direction, workspace_derivative,
                                        safe_distance, buffer,
                                        robot_pose_jacobian_derivative, q_dot);
    case VFI_CLASS::RPOINT_TO_LINE:
        return _compute_rpoint_to_line(robot_pose, robot_pose_jacobian,
                                       workspace_pose, workspace_attached_direction, workspace_derivative,
                                       safe_distance, buffer,
                                       robot_pose_jacobian_derivative, q_dot);
    case VFI_CLASS::RLINE_TO_LINE_ANGLE:
        return _compute_rline_to_line_angle(robot_pose, robot_pose_jacobian, robot_attached_direction,
                                            workspace_pose, workspace_attached_direction, workspace_derivative,
                                            safe_distance, buffer,
                                            robot_pose_jacobian_derivative, q_dot);
    case VFI_CLASS::RLINE_TO_LINE:
        throw std::runtime_error("VFI_CLASS::RLINE_TO_LINE is unsupported");
    case VFI_CLASS::RLINE_TO_POINT:
        throw std::runtime_error("VFI_CLASS::RLINE_TO_POINT is unsupported");
    }
    throw std::runtime_error("VFI_manager::_compute_environment_to_robot_data: Wrong VFI class!");
}

/**
 * @brief VFI_manager::add_vfi_rpoint_to_rpoint builds a rpoint-to-rpoint VFI constraint and adds it to the constraint stack matrix.
 *
 *                                      The VFIs are based on:
 *                                      M. M. Marinho, B. V. Adorno, K. Harada and M. Mitsuishi,
 *                                      Dynamic Active Constraints for Surgical Robots Using Vector-Field Inequalities,
 *                                      in IEEE Transactions on Robotics, vol. 35, no. 5, pp. 1166-1185, Oct. 2019, doi: 10.1109/TRO.2019.2920078.
 *
 * @param tag The tag of the constraint.
 * @param stack_position The position in the constraint stack. You can use any integer. However, once the tag
 *                       is associated with the tag, you need to keep using the same stack_position.
 * @param safe_distance The safe distance.
 * @param vfi_gain  The vfi gain.
 * @param robot_pose_jacobian_and_pose_one The tuple containing the pose Jacobian and pose of the first point attached to the robot
 * @param robot_pose_jacobian_and_pose_two The tuple containing the pose Jacobian and pose of the second point attached to the robot
 */
void VFI_manager::add_vfi_rpoint_to_rpoint(const std::string &tag,
                                           const int &stack_position,
                                           const double &safe_distance,
                                           const double &vfi_gain,
                                           const std::tuple<MatrixXd, DQ> &robot_pose_jacobian_and_pose_one,
                                           const std::tuple<MatrixXd, DQ> &robot_pose_jacobian_and_pose_two)
{
    _throw_if_second_order("VFI_manager::add_vfi_rpoint_to_rpoint: Second-order VFIs (LEVEL::ACCELERATIONS) require the "
                           "configuration velocities. Use add_vfi_constraint() with q_dot instead.");
    const VFI_DISTANCE_DATA data = _compute_rpoint_to_rpoint(std::get<1>(robot_pose_jacobian_and_pose_one),
                                                             std::get<0>(robot_pose_jacobian_and_pose_one),
                                                             std::get<1>(robot_pose_jacobian_and_pose_two),
                                                             std::get<0>(robot_pose_jacobian_and_pose_two),
                                                             safe_distance);
    _add_vfi_constraint(data, vfi_gain, 0, VectorXd(), VFI_Framework::DIRECTION::RESTRICTED_ZONE);
    _update_vfi_parameters_map(tag, stack_position, data.log);
}

/**
 * @brief VFI_manager::add_vfi_constraint builds a VFI constraint and adds it to the constraint stack matrix.
 *
 *                                      The VFIs are based on:
 *                                      M. M. Marinho, B. V. Adorno, K. Harada and M. Mitsuishi,
 *                                      Dynamic Active Constraints for Surgical Robots Using Vector-Field Inequalities,
 *                                      in IEEE Transactions on Robotics, vol. 35, no. 5, pp. 1166-1185, Oct. 2019, doi: 10.1109/TRO.2019.2920078.
 *
 *                                      The Cone primitive (RLINE_TO_LINE_ANGLE) is an implementation of
 *                                      J. J. Quiroz-Omaña and B. V. Adorno,
 *                                      Whole-Body Control With (Self) Collision Avoidance Using Vector Field Inequalities,
 *                                      in IEEE Robotics and Automation Letters, vol. 4, no. 4, pp. 4048-4053, Oct. 2019, doi: 10.1109/LRA.2019.2928783.
 *
 * @param tag The tag of the constraint.
 * @param stack_position The position in the constraint stack. You can use any integer. However, once the tag
 *                       is associated with the tag, you need to keep using the same stack_position.
 * @param direction The direction of the VFI. Use KEEP_ROBOT_OUTSIDE or KEEP_ROBOT_INSIDE.
 * @param vfi_class The VFI class.
 * @param safe_distance The safe distance
 * @param vfi_gain The VFI gain
 * @param robot_pose_jacobian The robot pose Jacobian
 * @param robot_pose The robot pose
 * @param robot_attached_direction The unit pure quaternion that represents the attached direction. For instance,
 *                Consider a reference frame "F", whose pose is given by the unid dual quaternion x=r+0.5*ε*t*r. Let's say you
 *                want to attach a Plücker line "dq_l" aligned with the z-axis of the "F" frame. Then, the line can be described
 *                as dq_l = l + ε*m, where l=r*robot_attached_direction*r.conj() denotes the line orientation and m represents the moment of the line.
 *                The robot attached direction in this case is k_.
 *
 * @param workspace_pose The pose of the workspace geometric primitive.
 * @param workspace_attached_direction The attached workspace direction.
 * @param workspace_derivative The time derivativ of the pose that represents the workspace geometric primitive.
 */
void VFI_manager::add_vfi_constraint(const std::string &tag,
                                       const int& stack_position,
                                       const DIRECTION &direction,
                                       const VFI_CLASS &vfi_class,
                                       const double &safe_distance,
                                       const double &vfi_gain,
                                       const MatrixXd &robot_pose_jacobian,
                                       const DQ &robot_pose,
                                       const DQ &robot_attached_direction,
                                       const DQ &workspace_pose,
                                       const DQ &workspace_attached_direction,
                                       const DQ &workspace_derivative)
{
    _throw_if_second_order("VFI_manager::add_vfi_constraint: Second-order VFIs (LEVEL::ACCELERATIONS) require the "
                           "configuration velocities. Use add_vfi_constraint() with q_dot instead.");
    // This signature does not have a buffer.
    const double buffer = 0;
    const VFI_DISTANCE_DATA data = _compute_environment_to_robot_data(vfi_class,
                                                                      robot_pose, robot_pose_jacobian,
                                                                      robot_attached_direction,
                                                                      workspace_pose, workspace_attached_direction,
                                                                      workspace_derivative,
                                                                      safe_distance, buffer);
    _add_vfi_constraint(data, vfi_gain, 0, VectorXd(), direction);
    _update_vfi_parameters_map(tag, stack_position, data.log);
}

/**
 * @brief VFI_manager::add_vfi_constraint builds a first-order VFI constraint from its build data and adds it to the
 *              constraint stack matrix. For LEVEL::ACCELERATIONS, use the overload that requires the configuration velocities.
 * @param build_data The data used to build the VFI.
 * @param stack_position The position in the constraint stack. Once it is associated with the tag, you need to keep
 *                       using the same stack_position.
 * @param robot_1 The kinematic model of the robot of the first entity.
 * @param q1 The configuration of robot_1.
 * @param robot_2 The kinematic model of the robot of the second entity. Used by ROBOT_TO_ROBOT VFIs only.
 * @param q2 The configuration of robot_2. Used by ROBOT_TO_ROBOT VFIs only.
 */
void VFI_manager::add_vfi_constraint(const VFI_BUILD_DATA& build_data,
                                     const int& stack_position,
                                     const std::shared_ptr<DQ_Kinematics>& robot_1,
                                     const VectorXd &q1,
                                     const std::shared_ptr<DQ_Kinematics>& robot_2,
                                     const VectorXd &q2)
{
    _throw_if_second_order("VFI_manager::add_vfi_constraint: Second-order VFIs (LEVEL::ACCELERATIONS) require the "
                           "configuration velocities. Use add_vfi_constraint() with q_dot instead.");
    _add_vfi_constraint_from_build_data(build_data, stack_position, robot_1, q1, VectorXd(), robot_2, q2, VectorXd());
}

/**
 * @brief VFI_manager::add_vfi_constraint builds a VFI constraint from its build data and adds it to the constraint
 *              stack matrix. For LEVEL::VELOCITIES, the configuration velocities are not used, and the VFI is the same
 *              as the one of the overload without them. For LEVEL::ACCELERATIONS, the VFI is second order. In that case,
 *              the workspace is required to be static, and the gains are required to satisfy the conditions in
 *              _check_second_order_gains().
 * @param build_data The data used to build the VFI.
 * @param stack_position The position in the constraint stack. Once it is associated with the tag, you need to keep
 *                       using the same stack_position.
 * @param robot_1 The kinematic model of the robot of the first entity.
 * @param q1 The configuration of robot_1.
 * @param q1_dot The configuration velocities of robot_1.
 * @param robot_2 The kinematic model of the robot of the second entity. Used by ROBOT_TO_ROBOT VFIs only.
 * @param q2 The configuration of robot_2. Used by ROBOT_TO_ROBOT VFIs only.
 * @param q2_dot The configuration velocities of robot_2. Used by ROBOT_TO_ROBOT VFIs only.
 */
void VFI_manager::add_vfi_constraint(const VFI_BUILD_DATA& build_data,
                                     const int& stack_position,
                                     const std::shared_ptr<DQ_Kinematics>& robot_1,
                                     const VectorXd &q1,
                                     const VectorXd &q1_dot,
                                     const std::shared_ptr<DQ_Kinematics>& robot_2,
                                     const VectorXd &q2,
                                     const VectorXd &q2_dot)
{
    if (level_ == LEVEL::VELOCITIES)
    {
        _add_vfi_constraint_from_build_data(build_data, stack_position, robot_1, q1, VectorXd(), robot_2, q2, VectorXd());
        return;
    }
    if (q1_dot.size() == 0 || (build_data.vfi_type == VFI_TYPE::ROBOT_TO_ROBOT && q2_dot.size() == 0))
        throw std::runtime_error("VFI_manager::add_vfi_constraint: Second-order VFIs (LEVEL::ACCELERATIONS) require the "
                                 "configuration velocities. However, the VFI TAG=\"" + build_data.tag + "\" received an empty q_dot.");
    _add_vfi_constraint_from_build_data(build_data, stack_position, robot_1, q1, q1_dot, robot_2, q2, q2_dot);
}

/**
 * @brief VFI_manager::_add_vfi_constraint_from_build_data builds a VFI constraint from its build data and adds it
 *              to the constraint stack matrix.
 * @param build_data The data used to build the VFI.
 * @param stack_position The position in the constraint stack.
 * @param robot_1 The kinematic model of the robot of the first entity.
 * @param q1 The configuration of robot_1.
 * @param q1_dot The configuration velocities of robot_1. If empty, the VFI is first order.
 * @param robot_2 The kinematic model of the robot of the second entity. Used by ROBOT_TO_ROBOT VFIs only.
 * @param q2 The configuration of robot_2. Used by ROBOT_TO_ROBOT VFIs only.
 * @param q2_dot The configuration velocities of robot_2. Used by second-order ROBOT_TO_ROBOT VFIs only.
 */
void VFI_manager::_add_vfi_constraint_from_build_data(const VFI_BUILD_DATA& build_data,
                                                      const int& stack_position,
                                                      const std::shared_ptr<DQ_Kinematics>& robot_1,
                                                      const VectorXd &q1,
                                                      const VectorXd &q1_dot,
                                                      const std::shared_ptr<DQ_Kinematics>& robot_2,
                                                      const VectorXd &q2,
                                                      const VectorXd &q2_dot)
{
    if (!robot_1)
        throw std::runtime_error("VFI_manager::add_vfi_constraint: Invalid robot_1 pointer!");
    if (build_data.vfi_type == VFI_manager::VFI_TYPE::ENVIRONMENT_TO_ROBOT)
    {
        const auto [robot_pose, robot_pose_jacobian]  =
            _get_robot_pose_and_pose_jacobian(robot_1, q1,
                                              build_data.joint_index_one,
                                              build_data.primitive_offsets_one.at(0));
        const MatrixXd robot_pose_jacobian_derivative = q1_dot.size() > 0 ?
            _get_robot_pose_jacobian_derivative(robot_1, q1, q1_dot,
                                                build_data.joint_index_one,
                                                build_data.primitive_offsets_one.at(0)) : MatrixXd();
        const VFI_DISTANCE_DATA data = _compute_environment_to_robot_data(build_data.vfi_class,
                                                                          robot_pose, robot_pose_jacobian,
                                                                          build_data.robot_attached_direction,
                                                                          build_data.environment_poses.at(0),
                                                                          build_data.environment_attached_direction,
                                                                          build_data.workspace_derivative,
                                                                          build_data.safe_distance,
                                                                          build_data.buffer,
                                                                          robot_pose_jacobian_derivative,
                                                                          q1_dot);
        // The gains are checked after the geometry, so a VFI class without second-order support reports that first.
        if (q1_dot.size() > 0)
            _check_second_order_gains(build_data.tag, build_data.vfi_gain, build_data.vfi_derivative_gain);
        _add_vfi_constraint(data, build_data.vfi_gain, build_data.vfi_derivative_gain, q1_dot, build_data.direction);
        _update_vfi_parameters_map(build_data.tag, stack_position, data.log);
    }else
    {
        if (!robot_2)
            throw std::runtime_error("VFI_manager::add_vfi_constraint: Invalid robot_2 pointer!");

        switch(build_data.vfi_class)
        {

        case VFI_Framework::VFI_CLASS::RPOINT_TO_POINT:
        {
            const int index_1 = build_data.joint_index_one;
            const DQ offset_1 = build_data.primitive_offsets_one.at(0);

            DQ x1 =  (robot_1->fkm(q1, index_1))*offset_1;
            MatrixXd J1 = haminus8(offset_1)*robot_1->pose_jacobian(q1, index_1);

            const int index_2 = build_data.joint_index_two;
            const DQ offset_2 = build_data.primitive_offsets_two.at(0);

            DQ x2 =  (robot_2->fkm(q2, index_2))*offset_2;
            MatrixXd J2 = haminus8(offset_2)*robot_2->pose_jacobian(q2, index_2);

            MatrixXd J1_dot;
            MatrixXd J2_dot;
            if (q1_dot.size() > 0)
            {
                J1_dot = haminus8(offset_1)*robot_1->pose_jacobian_derivative(q1, q1_dot, index_1);
                J2_dot = haminus8(offset_2)*robot_2->pose_jacobian_derivative(q2, q2_dot, index_2);
            }
            // As in the first-order VFI, both entities share a single configuration vector. Therefore, q1_dot is used.
            const VFI_DISTANCE_DATA data = _compute_rpoint_to_rpoint(x1, J1, x2, J2, build_data.safe_distance,
                                                                     J1_dot, J2_dot, q1_dot);
            if (q1_dot.size() > 0)
                _check_second_order_gains(build_data.tag, build_data.vfi_gain, build_data.vfi_derivative_gain);
            _add_vfi_constraint(data, build_data.vfi_gain, build_data.vfi_derivative_gain, q1_dot,
                                VFI_Framework::DIRECTION::RESTRICTED_ZONE);
            _update_vfi_parameters_map(build_data.tag, stack_position, data.log);
            break;
        }
        default:
           throw std::runtime_error("VFI_manager::add_vfi_constraint: For VFI of type ROBOT_TO_ROBOT "
                                     "the VFI CLASS POINT_TO_RPOINT is the only one supported!");
        }
    }
}

/**
 * @brief VFI_manager::set_configuration_limits sets the configuration limits
 * @param configuration_limits A tuple containing the configuration limits. Example: {q_lower_bound, q_upper_bound}
 * @note Kept for backward compatibility with LEVEL::VELOCITIES. The joint limits are expected to be handled by
 *       the controller. They are not supported for LEVEL::ACCELERATIONS.
 */
void VFI_manager::set_configuration_limits(const std::tuple<VectorXd, VectorXd>& configuration_limits)
{
    const VectorXd q_lower_bound = std::get<0>(configuration_limits);
    const VectorXd q_upper_bound = std::get<1>(configuration_limits);
    DQ_robotics_extensions::Checkers::check_equal_sizes(q_lower_bound, q_upper_bound, DQ_robotics_extensions::Checkers::MODE::PANIC,
                              std::string("The sizes are incompatibles. q_lower_bound has size ") + std::to_string(q_lower_bound.size())
                            + std::string(" and q_upper_bound has size ") + std::to_string(q_upper_bound.size()));
    DQ_robotics_extensions::Checkers::check_equal_sizes(q_lower_bound, VectorXd::Zero(dim_configuration_),DQ_robotics_extensions::Checkers::MODE::PANIC,
                        std::string("The sizes are incompatibles. The joint limits have size ") + std::to_string(q_lower_bound.size())
                            + std::string(" and the robot configuration has size ") + std::to_string(dim_configuration_));
    q_min_ = q_lower_bound;
    q_max_ = q_upper_bound;

}

/**
 * @brief VFI_manager::set_configuration_velocity_limits sets the configuration velocity limits
 * @param configuration_velocity_limits A tuple containing the configuration velocity limits.
 *                      Example: {q_dot_lower_bound, q_dot_upper_bound}
 * @note Kept for backward compatibility with LEVEL::VELOCITIES. The joint limits are expected to be handled by
 *       the controller. They are not supported for LEVEL::ACCELERATIONS.
 */
void VFI_manager::set_configuration_velocity_limits(const std::tuple<VectorXd, VectorXd> &configuration_velocity_limits)
{
    const VectorXd q_dot_lower_bound = std::get<0>(configuration_velocity_limits);
    const VectorXd q_dot_upper_bound = std::get<1>(configuration_velocity_limits);
    DQ_robotics_extensions::Checkers::check_equal_sizes(q_dot_lower_bound, q_dot_upper_bound, DQ_robotics_extensions::Checkers::MODE::PANIC,
                        std::string("The sizes are incompatibles. q_dot_lower_bound has size ") + std::to_string(q_dot_lower_bound.size())
                            + std::string(" and q_dot_upper_bound has size ") + std::to_string(q_dot_upper_bound.size()));
    DQ_robotics_extensions::Checkers::check_equal_sizes(q_dot_lower_bound, VectorXd::Zero(dim_configuration_), DQ_robotics_extensions::Checkers::MODE::PANIC,
                        std::string("The sizes are incompatibles. The joint limits have size ") + std::to_string(q_dot_lower_bound.size())
                            + std::string(" and the robot configuration has size ") + std::to_string(dim_configuration_));
    q_dot_min_ = q_dot_lower_bound;
    q_dot_max_ = q_dot_upper_bound;

}


/**
 * @brief VFI_manager::get_configuration_limits returns the configuration limits.
 * @return The configuration limits: limits {q_lower_bound, q_upper_bound}
 * @note Kept for backward compatibility with LEVEL::VELOCITIES. The joint limits are expected to be handled by
 *       the controller. They are not supported for LEVEL::ACCELERATIONS.
 */
std::tuple<VectorXd, VectorXd> VFI_manager::get_configuration_limits() const
{
    return {q_min_, q_max_};
}


/**
 * @brief VFI_manager::get_configuration_velocity_limits returns the configuration velocity limits.
 * @return The configuration velocity limits: {q_dot_lower_bound, q_dot_upper_bound}
 * @note Kept for backward compatibility with LEVEL::VELOCITIES. The joint limits are expected to be handled by
 *       the controller. They are not supported for LEVEL::ACCELERATIONS.
 */
std::tuple<VectorXd, VectorXd> VFI_manager::get_configuration_velocity_limits() const
{
    return {q_dot_min_, q_dot_max_};
}

/**
 * @brief VFI_manager::get_inequality_constraints returns a tuple with the inequality constraints given by
 *                                                 Ax <= b
 * @return A tuple containing the inequality constraints {A,b}.
 */
std::tuple<MatrixXd, VectorXd> VFI_manager::get_inequality_constraints()
{
    return constraint_manager_->get_inequality_constraints();
}

/**
 * @brief VFI_manager::get_vfi_distance_error gets the distance error computed in the tag-specified VFI. Some VFIs are implemented
 *                      using the square distance error, which is computed as
 *                              square_distance_error = square_d - square_safe_distance.
 *                      In such cases however, this method is going to return
 *                      distance_error = sqrt(square_d) - sqrt(square_safe_distance).
 *
 * @param tag The tag of the constraint.
 * @return The desired distance error.
 */
double VFI_manager::get_vfi_distance_error(const std::string &tag)
{
    return _get_data_from_vfi_parameters_map(tag).distance_error;
}


/**
 * @brief VFI_manager::get_line_to_line_angle gets the angle between the two Plücker line orientations when the VFI used is RLINE_TO_LINE_ANGLE.
 *              For other VFI classes, an exception is thrown.
 *              Note that the safe angle is not taken into account. If you want to include the safe angle, consider using
 *              ferror = get_vfi_distance_error(tag), which will return
 *                          ferror = f-fsafe,
 *              where f = 2-2*cos(phi) and fsafe = 2-2*cos(safe_angle).
 *
 * @param tag The tag of the constraint.
 * @return the two Plücker line orientations.
 */
double VFI_manager::get_line_to_line_angle(const std::string &tag)
{
    auto data = _get_data_from_vfi_parameters_map(tag);
    switch (data.vfi_class) {
    case VFI_Framework::VFI_CLASS::RLINE_TO_LINE_ANGLE:
        return _get_data_from_vfi_parameters_map(tag).line_to_line_angle_rad;
    case VFI_Framework::VFI_CLASS::RLINE_TO_LINE:
        throw std::runtime_error("VFI_manager::get_line_to_line_angle: not supported for RLINE_TO_LINE. "
                                 "However, your constraint TAG=\""+tag+"\" is "+map_vfiClass_to_string(data.vfi_class));
    default:
        throw std::runtime_error("VFI_manager::get_line_to_line_angle is available for RLINE_TO_LINE_ANGLE only. "
                                 "However, your constraint TAG=\""+tag+"\" is "+map_vfiClass_to_string(data.vfi_class));
    }

}

/**
 * @brief VFI_manager::get_vfi_log_data returns a tuple containing the vfi log data. This is useful for debugging.
 * @param tag The tag of the constraint.
 * @return A tuple containing the vfi log data
 *      {distance, square_distance, distance_error, square_distance_error, line_to_line_angle_rad, vfi_class}
 *
 */
std::tuple<double, double, double, double, double, std::string> VFI_manager::get_vfi_log_data(const std::string &tag)
{
    const auto data = _get_data_from_vfi_parameters_map(tag);
    return {data.distance,
            data.square_distance,
            data.distance_error,
            data.square_distance_error,
            data.line_to_line_angle_rad,
            map_vfiClass_to_string(data.vfi_class)};
}


std::tuple<DQ, MatrixXd> VFI_manager::_get_robot_pose_and_pose_jacobian(const std::shared_ptr<DQ_Kinematics>& robot,
                                                                        const VectorXd &q,
                                                                        const int& index,
                                                                        const DQ& offset)
{
    const int robot_dim = robot->get_dim_configuration_space();
    DQ x = (robot->fkm(q, index))*offset;
    MatrixXd J = haminus8(offset)*robot->pose_jacobian(q, index);
    if (J.cols() != robot_dim)
        J = DQ_robotics_extensions::Numpy::resize(J, J.rows(), robot_dim);
    return {x, J};
}

/**
 * @brief VFI_manager::_get_robot_pose_jacobian_derivative returns the time derivative of the pose Jacobian of a frame
 *              attached to the robot, with the same columns as the pose Jacobian returned by _get_robot_pose_and_pose_jacobian().
 *              Since the offset is constant, the derivative is haminus8(offset)*pose_jacobian_derivative.
 * @param robot The kinematic model of the robot.
 * @param q The robot configuration.
 * @param q_dot The robot configuration velocities.
 * @param index The joint index in which the frame is kinematically attached.
 * @param offset The offset of the frame with respect to the joint frame.
 * @return The time derivative of the pose Jacobian.
 */
MatrixXd VFI_manager::_get_robot_pose_jacobian_derivative(const std::shared_ptr<DQ_Kinematics>& robot,
                                                          const VectorXd &q,
                                                          const VectorXd &q_dot,
                                                          const int& index,
                                                          const DQ& offset)
{
    const int robot_dim = robot->get_dim_configuration_space();
    MatrixXd J_dot = haminus8(offset)*robot->pose_jacobian_derivative(q, q_dot, index);
    if (J_dot.cols() != robot_dim)
        J_dot = DQ_robotics_extensions::Numpy::resize(J_dot, J_dot.rows(), robot_dim);
    return J_dot;
}



}
