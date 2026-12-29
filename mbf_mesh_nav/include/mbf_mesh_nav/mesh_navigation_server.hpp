/*
 *  Copyright 2020, Sebastian Pütz
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *  1. Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *
 *  2. Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *
 *  3. Neither the name of the copyright holder nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *
 *  authors:
 *    Sebastian Pütz <spuetz@uni-osnabrueck.de>
 *
 */

#ifndef MBF_MESH_NAV__MESH_NAVIGATION_SERVER_HPP
#define MBF_MESH_NAV__MESH_NAVIGATION_SERVER_HPP

#include <mutex>


#include <mbf_abstract_nav/abstract_navigation_server.hpp>
#include "mesh_plugin_factory_set.hpp"

#include "mesh_controller_execution.hpp"
#include "mesh_planner_execution.hpp"
#include "mesh_recovery_execution.hpp"

#include <mbf_msgs/srv/check_path.hpp>
#include <mbf_msgs/srv/check_pose.hpp>
#include <std_srvs/srv/empty.hpp>
#include <rclcpp/rclcpp.hpp>

#include <mbf_abstract_nav/abstract_planner_execution.hpp>
#include <mbf_abstract_nav/abstract_controller_execution.hpp>
#include <mbf_abstract_nav/abstract_recovery_execution.hpp>

#include <mbf_abstract_core/abstract_planner.hpp>
#include <mbf_abstract_core/abstract_controller.hpp>
#include <mbf_abstract_core/abstract_recovery.hpp>


namespace mbf_mesh_nav
{
/**
 * @defgroup move_base_server Move Base Server
 * @brief Classes belonging to the Move Base Server level.
 */

/**
 * @brief The MeshNavigationServer makes Move Base Flex backwards compatible to
 * the old move_base. It combines the execution classes which use the
 * nav_core/BaseLocalPlanner, nav_core/BaseMeshPlanner and the
 *        nav_core/RecoveryBehavior base classes as plugin interfaces. These
 * plugin interface are the same for the old move_base
 *
 * Supports both mesh_core and simple_core plugins.
 *
 * @ingroup navigation_server move_base_server
 */
class MeshNavigationServer : public mbf_abstract_nav::AbstractNavigationServer
{
public:
  typedef std::shared_ptr<mesh_map::MeshMap> MeshPtr;

  typedef std::shared_ptr<MeshNavigationServer> Ptr;

  using Base = mbf_abstract_nav::AbstractNavigationServer;

  /**
   * @brief Constructor. Loads plugins of the mesh_core and the simple_core types with MeshPluginFactorySet.
   * @param tf_listener_ptr Shared pointer to a common TransformListener
   * @param node The node the server runs on
   */
  MeshNavigationServer(const TFPtr& tf_listener_ptr, const rclcpp::Node::SharedPtr& node);

  /**
   * @brief Destructor
   */
  virtual ~MeshNavigationServer();

  virtual void stop();

  //! shared pointer to a new @ref planner_execution "PlannerExecution"
  virtual mbf_abstract_nav::AbstractPlannerExecution::Ptr
    newPlannerExecution(const std::string &plugin_name, const mbf_abstract_core::AbstractPlanner::Ptr plugin_ptr);

  //! shared pointer to a new @ref controller_execution "ControllerExecution"
  virtual mbf_abstract_nav::AbstractControllerExecution::Ptr
    newControllerExecution(const std::string &plugin_name, const mbf_abstract_core::AbstractController::Ptr plugin_ptr);

  //! shared pointer to a new @ref recovery_execution "RecoveryExecution"
  virtual mbf_abstract_nav::AbstractRecoveryExecution::Ptr
    newRecoveryExecution(const std::string &plugin_name, const mbf_abstract_core::AbstractRecovery::Ptr plugin_ptr);

  /**
   * @brief Callback method for the check_pose_cost service
   * @param request Request object, see the mbf_msgs/srv/CheckPose service
   * definition file.
   * @param response Response object, see the mbf_msgs/srv/CheckPose service
   * definition file.
   */
  void callServiceCheckPoseCost(std::shared_ptr<rmw_request_id_t> request_header, std::shared_ptr<mbf_msgs::srv::CheckPose::Request> request, std::shared_ptr<mbf_msgs::srv::CheckPose::Response> response);

  /**
   * @brief Callback method for the check_path_cost service
   * @param request Request object, see the mbf_msgs/srv/CheckPath service
   * definition file.
   * @param response Response object, see the mbf_msgs/srv/CheckPath service
   * definition file.
   */
  void callServiceCheckPathCost(std::shared_ptr<rmw_request_id_t> request_header, std::shared_ptr<mbf_msgs::srv::CheckPath::Request> request, std::shared_ptr<mbf_msgs::srv::CheckPath::Response> response);

  /**
   * @brief Callback method for the make_plan service
   * @param request Empty request object.
   * @param response Empty response object.
   */
  void callServiceClearMesh(std::shared_ptr<rmw_request_id_t> request_header, std::shared_ptr<std_srvs::srv::Empty::Request> request, std::shared_ptr<std_srvs::srv::Empty::Response> response);

private:
  /**
   * @brief Constructor that the public constructor delegates to, so the mesh exists before the plugin factories that
   *        need it are passed to the base class.
   */
  MeshNavigationServer(const TFPtr& tf_listener_ptr, const rclcpp::Node::SharedPtr& node, const MeshPtr& mesh_ptr);

  //! Shared pointer to the common global mesh
  MeshPtr mesh_ptr_;

  //! Service Server to clear the mesh
  rclcpp::Service<std_srvs::srv::Empty>::SharedPtr clear_mesh_srv_;

  //! Service Server for the check_pose_cost service
  rclcpp::Service<mbf_msgs::srv::CheckPose>::SharedPtr check_pose_cost_srv_;

  //! Service Server for the check_path_cost service
  rclcpp::Service<mbf_msgs::srv::CheckPath>::SharedPtr check_path_cost_srv_;

  //! Start/stop meshs mutex; concurrent calls to start can lead to segfault
  std::mutex check_meshs_mutex_;
};

} /* namespace mbf_mesh_nav */

#endif /* MBF_MESH_NAV__MESH_NAVIGATION_SERVER_HPP */
