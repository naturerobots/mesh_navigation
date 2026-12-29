/*
 *  mesh_plugin_factory_set.hpp
 */

#ifndef MBF_MESH_NAV__MESH_PLUGIN_FACTORY_SET_HPP
#define MBF_MESH_NAV__MESH_PLUGIN_FACTORY_SET_HPP

#include <memory>

#include <mbf_abstract_nav/pluginlib_factory.hpp>
#include <mbf_mesh_core/mesh_controller.hpp>
#include <mbf_mesh_core/mesh_planner.hpp>
#include <mbf_mesh_core/mesh_recovery.hpp>
#include <mbf_simple_nav/simple_plugin_factory_set.hpp>
#include <mesh_map/mesh_map.hpp>

namespace mbf_mesh_nav
{

/**
 * @brief The plugin factories of the MeshNavigationServer: the mbf_simple_core factories of SimplePluginFactorySet plus
 *        one pluginlib factory per mbf_mesh_core plugin type. mbf_mesh_core has no plan refiner, so plan refiners
 *        come from the simple factories only.
 */
class MeshPluginFactorySet : public mbf_simple_nav::SimplePluginFactorySet
{
public:
  /**
   * @param mesh_ptr The mesh map the mesh plugins are initialized with
   */
  explicit MeshPluginFactorySet(std::shared_ptr<mesh_map::MeshMap> mesh_ptr);

  void setInitializers(const TFPtr & tf_listener_ptr, const rclcpp::Node::SharedPtr & node) override;

  FactoryList<mbf_abstract_core::AbstractPlanner::Ptr> getPlannerPluginFactories() override;
  FactoryList<mbf_abstract_core::AbstractController::Ptr> getControllerPluginFactories() override;
  FactoryList<mbf_abstract_core::AbstractRecovery::Ptr> getRecoveryPluginFactories() override;

protected:
  mbf_abstract_nav::PluginlibFactory<mbf_mesh_core::MeshPlanner, mbf_abstract_core::AbstractPlanner::Ptr>
    mesh_planner_plugin_factory_{"mbf_mesh_core", "mbf_mesh_core::MeshPlanner"};
  mbf_abstract_nav::PluginlibFactory<mbf_mesh_core::MeshController, mbf_abstract_core::AbstractController::Ptr>
    mesh_controller_plugin_factory_{"mbf_mesh_core", "mbf_mesh_core::MeshController"};
  mbf_abstract_nav::PluginlibFactory<mbf_mesh_core::MeshRecovery, mbf_abstract_core::AbstractRecovery::Ptr>
    mesh_recovery_plugin_factory_{"mbf_mesh_core", "mbf_mesh_core::MeshRecovery"};

private:
  std::shared_ptr<mesh_map::MeshMap> mesh_ptr_;
};

} /* namespace mbf_mesh_nav */

#endif /* MBF_MESH_NAV__MESH_PLUGIN_FACTORY_SET_HPP */
