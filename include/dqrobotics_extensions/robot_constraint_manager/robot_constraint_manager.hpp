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
#include <dqrobotics/robot_modeling/DQ_Kinematics.h>
#include <dqrobotics/interfaces/coppeliasim/DQ_CoppeliaSimInterfaceZMQ.h>
#include <dqrobotics/interfaces/coppeliasim/DQ_CoppeliaSimRobot.h>
#include <dqrobotics_extensions/robot_constraint_manager/vfi_manager.hpp>
#include <dqrobotics_extensions/robot_constraint_editor/vfi_configuration_file.hpp>
#include <dqrobotics/utils/DQ_Math.h>
#include <memory>
#include <tuple>
#include <unordered_map>
#include <unordered_set>

using namespace Eigen;
using namespace DQ_robotics;

namespace DQ_robotics_extensions
{


class RobotConstraintManager
{
public:
    // Deprecated
    struct YAML_RAW_DATA{
        std::string vfi_mode;
        std::string cs_entity_one_or_environment;
        std::string cs_entity_two_or_robot;
        std::string entity_one_primitive_type_or_environment;
        std::string entity_two_primitive_type_or_robot;
        int joint_index_one_or_joint_index;
        int joint_index_two;
        double safe_distance;
        double vfi_gain;
        std::string direction;
        std::string entity_robot_attached_direction;
        std::string entity_environment_attached_direction;
        std::string tag;
    };





private:
    class Impl;
    std::shared_ptr<Impl> impl_;

    //----Used only by the deprecated constructors. Remove them together with those constructors.----
    std::vector<DQ> _get_coppeliasim_offsets(const std::vector<std::string>& primitives,
                                             const int& robot_index,
                                             const int& joint_index);
    std::vector<DQ> _get_workspace_poses(const std::vector<std::string>& entity_environment_primitives);
    //-----------------------------------------------------------------------------------------------

    VFIConfigurationFile::Data _get_data_v2(const std::string& tag) const;
    VFI_manager::VFI_BUILD_DATA _get_vfi_build_data(const std::string& tag, const std::string& method_name) const;
    std::tuple<MatrixXd, VectorXd> _get_inequality_constraints(const VectorXd& q,
                                                               const VectorXd& q_dot,
                                                               const bool& include_configuration_constraints,
                                                               const bool& include_configuration_velocity_constraints);

    std::vector<VFIConfigurationFile::Data> data_list_;
    std::unordered_map<std::string, VFIConfigurationFile::Data> data_map_;
    VFIConfigurationFile::DOCUMENT_V3 document_v3_;
    std::unordered_map<std::string, VFIConfigurationFile::DataV3> data_v3_map_;
    // For each environment entity, the (tag, index in environment_poses) of the VFIs that use it.
    std::unordered_map<std::string, std::vector<std::pair<std::string, std::size_t>>> environment_entity_usage_;
    std::unordered_map<std::string, std::vector<std::tuple<std::string, bool, std::size_t>>> robot_entity_usage_;
    std::unordered_set<std::string> shared_entity_warned_tags_;
    void _warn_if_shared_environment_entity(const std::string& tag, const std::string& method_name);

    VFIConfigurationFile::BASE_DATA _get_base_data(const std::string& tag) const;

protected:

    //std::vector<VFI_BUILD_DATA> vfi_build_data_list_;
    std::unordered_map<std::string, VFI_manager::VFI_BUILD_DATA> vfi_build_data_map_;
    std::unordered_map<std::string, bool> vfi_enable_status_map_;
    std::unordered_set<std::string> computed_vfi_tags_;
    bool _is_known_and_not_computed(const std::string& tag) const;
    //----Used only by the deprecated constructors. Remove them together with those constructors.----
    std::vector<YAML_RAW_DATA> yaml_raw_data_list_;
    std::unordered_map<std::string, YAML_RAW_DATA> yaml_raw_data_map_;
    //-----------------------------------------------------------------------------------------------

protected:
    std::shared_ptr<DQ_CoppeliaSimInterface> cs_;
    std::string config_path_;
    VFI_Framework::LEVEL level_;
    std::shared_ptr<DQ_Kinematics> robot_;
    std::shared_ptr<DQ_CoppeliaSimRobot> coppelia_robot_;
    std::shared_ptr<DQ_robotics_extensions::VFI_manager> VFI_M_;
    std::shared_ptr<DQ_robotics_extensions::VFIConfigurationFile> config_file_reader_;
    bool rce_compatible_;
    int robot_index_convention_;
    int vfi_file_version_{0}; // 0: legacy file used by the deprecated constructor
    bool vfi_zero_indexed_;

    double configuration_limit_constraint_gain_;

    int number_of_constraints_;

    bool verbosity_{true};

    //----Used only by the deprecated constructors. Remove them together with those constructors.----
    DQ   _get_robot_primitive_offset_from_coppeliasim(const std::string& object_name, const int& joint_index);
    void _initial_settings();
    void _check_unit(const std::string& unit);
    void _create_build_data_v2();
    //-----------------------------------------------------------------------------------------------

    //void _set_vfi_configuration_constraints_gain(const double& vfi_position_constraints_gain);
    void _create_build_data_v3();
    void _add_build_data(const VFI_manager::VFI_BUILD_DATA& vfi_data);
public:
    [[deprecated("This constructor is deprecated")]]
    RobotConstraintManager(const std::shared_ptr<DQ_CoppeliaSimInterface>& coppelia_interface,
                           const std::shared_ptr<DQ_CoppeliaSimRobot>& coppeliasim_robot,
                           const std::shared_ptr<DQ_Kinematics>& robot,
                           const std::string &yaml_file_path,
                           const bool& verbosity = false,
                           const VFI_manager::LEVEL& level = VFI_manager::LEVEL::VELOCITIES);

    [[deprecated("This constructor is deprecated. Use a version 3 configuration file with the constructor "
                 "that does not require CoppeliaSim.")]]
    RobotConstraintManager(const std::shared_ptr<DQ_CoppeliaSimInterface>& coppelia_interface,
                           const std::shared_ptr<DQ_CoppeliaSimRobot>& coppeliasim_robot,
                           const std::shared_ptr<DQ_Kinematics>& robot,
                           const std::shared_ptr<VFIConfigurationFile>& config_file_reader,
                           const std::string &yaml_file_path,
                           const bool& verbosity = false,
                           const VFI_manager::LEVEL& level = VFI_manager::LEVEL::VELOCITIES);


    RobotConstraintManager(const std::shared_ptr<DQ_Kinematics>& robot,
                           const std::shared_ptr<VFIConfigurationFile>& config_file_reader,
                           const std::string &yaml_file_path,
                           const bool& verbosity = false,
                           const VFI_manager::LEVEL& level = VFI_manager::LEVEL::VELOCITIES);


    int get_number_of_vfi_constraints() const;

    void add_inequality_constraint(const MatrixXd& A, const VectorXd& b);
    std::tuple<MatrixXd, VectorXd> get_inequality_constraints(const VectorXd& q,
                                                              const bool& include_configuration_constraints=true,
                                                              const bool& include_configuration_velocity_constraints=true
                                                              );
    std::tuple<MatrixXd, VectorXd> get_inequality_constraints(const VectorXd& q,
                                                              const VectorXd& q_dot,
                                                              const bool& include_configuration_constraints=true,
                                                              const bool& include_configuration_velocity_constraints=true);

    std::tuple<double, double, double, double, double, std::string> get_vfi_log_data(const std::string &tag) const;
    std::tuple<int, DQ, int, DQ> get_primitive_index_and_offset(const std::string& tag) const;

    [[deprecated("This method is deprecated")]]
    YAML_RAW_DATA get_raw_yaml_data(const std::string& tag) const;

    VFI_manager::VFI_BUILD_DATA get_vfi_build_data(const std::string& tag) const;

    [[deprecated("This method is deprecated. Version 2 files require the deprecated constructors. Use get_data_v3() instead.")]]
    VFIConfigurationFile::Data get_data(const std::string& tag) const;
    VFIConfigurationFile::DataV3 get_data_v3(const std::string& tag) const;
    VFIConfigurationFile::Document get_document() const;

    //Methods to obtaint the parameters of a VFI. The buffer and the gains can be updated after loading the configuration file.
    double get_buffer(const std::string& tag) const;
    double get_safe_distance(const std::string& tag) const;
    double get_vfi_gain(const std::string& tag) const;
    double get_vfi_derivative_gain(const std::string& tag) const;

    std::string get_vfi_direction(const std::string& tag) const;
    std::string get_vfi_type(const std::string& tag) const;

    [[deprecated("This method is deprecated. Use get_entity_one_or_entity_environment_names() instead.")]]
    std::vector<std::string> get_coppeliasim_entity_one_or_entity_environment_names(const std::string& tag) const;
    [[deprecated("This method is deprecated. Use get_entity_two_or_entity_robot_names() instead.")]]
    std::vector<std::string> get_coppeliasim_entity_two_or_entity_robot_names(const std::string& tag) const;

    std::vector<std::string> get_entity_one_or_entity_environment_names(const std::string& tag) const;
    std::vector<std::string> get_entity_two_or_entity_robot_names(const std::string& tag) const;




    std::vector<std::string> get_vfi_tags() const;
    double get_vfi_distance_error(const std::string& tag) const;
    double get_line_to_line_angle(const std::string& tag) const;
    void show_vfi_build_data(const std::string& tag) const;
    void update_vfi_workspace_pose(const std::string& tag, const DQ& workspace_pose);
    void update_vfi_workspace_derivative(const std::string& tag, const DQ& workspace_derivative);
    void update_environment_entity_pose(const std::string& name, const DQ& pose);
    void update_environment_entity_derivative(const std::string& name, const DQ& derivative);
    void update_robot_entity_offset(const std::string& name, const DQ& offset);
    void update_vfi_buffer(const std::string& tag, const double& buffer);
    void set_vfi_gain(const std::string& tag, const double& vfi_gain);
    void set_vfi_gains(const std::string& tag, const double& vfi_derivative_gain, const double& vfi_gain);

    void set_vfi_status(const std::string& tag, const bool& status);
    void enable_vfi(const std::string& tag);
    void disable_vfi(const std::string& tag);

    std::tuple<VectorXd, VectorXd> get_configuration_limits() const;
    std::tuple<VectorXd, VectorXd> get_configuration_velocity_limits() const;
    void set_configuration_limits(const std::tuple<VectorXd, VectorXd>& configuration_limits);
    void set_configuration_limits_gain(const double& configuration_limits_gain);
    void set_configuration_velocity_limits(const std::tuple<VectorXd, VectorXd> &configuration_velocity_limits);

};
}
