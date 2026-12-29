/*
 *  mesh_plugin_factory_set.cpp
 */

#include "mbf_mesh_nav/mesh_plugin_factory_set.hpp"

#include <string>
#include <utility>

namespace mbf_mesh_nav
{

MeshPluginFactorySet::MeshPluginFactorySet(std::shared_ptr<mesh_map::MeshMap> mesh_ptr)
  : mesh_ptr_(std::move(mesh_ptr))
{
}

void MeshPluginFactorySet::setInitializers(const TFPtr & tf_listener_ptr, const rclcpp::Node::SharedPtr & node)
{
  SimplePluginFactorySet::setInitializers(tf_listener_ptr, node);

  auto mesh_ptr = mesh_ptr_;
  mesh_planner_plugin_factory_.setInitializer(
    [mesh_ptr, node](mbf_mesh_core::MeshPlanner & planner, const std::string & name) {
      return planner.initialize(name, mesh_ptr, node);
    });
  mesh_controller_plugin_factory_.setInitializer(
    [tf_listener_ptr, mesh_ptr, node](mbf_mesh_core::MeshController & controller, const std::string & name) {
      return controller.initialize(name, tf_listener_ptr, mesh_ptr, node);
    });
  mesh_recovery_plugin_factory_.setInitializer(
    [tf_listener_ptr, mesh_ptr, node](mbf_mesh_core::MeshRecovery & recovery, const std::string & name) {
      return recovery.initialize(name, tf_listener_ptr, mesh_ptr, node);
    });
}

MeshPluginFactorySet::FactoryList<mbf_abstract_core::AbstractPlanner::Ptr>
MeshPluginFactorySet::getPlannerPluginFactories()
{
  auto factories = SimplePluginFactorySet::getPlannerPluginFactories();
  factories.insert(factories.begin(), &mesh_planner_plugin_factory_);
  return factories;
}

MeshPluginFactorySet::FactoryList<mbf_abstract_core::AbstractController::Ptr>
MeshPluginFactorySet::getControllerPluginFactories()
{
  auto factories = SimplePluginFactorySet::getControllerPluginFactories();
  factories.insert(factories.begin(), &mesh_controller_plugin_factory_);
  return factories;
}

MeshPluginFactorySet::FactoryList<mbf_abstract_core::AbstractRecovery::Ptr>
MeshPluginFactorySet::getRecoveryPluginFactories()
{
  auto factories = SimplePluginFactorySet::getRecoveryPluginFactories();
  factories.insert(factories.begin(), &mesh_recovery_plugin_factory_);
  return factories;
}

} /* namespace mbf_mesh_nav */
