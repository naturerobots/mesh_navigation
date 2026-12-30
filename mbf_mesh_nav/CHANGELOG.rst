^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package mbf_mesh_nav
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Forthcoming
-----------
* Remove MeshPlannerExecution, MeshControllerExecution and MeshRecoveryExecution, including their headers. They were not used, as the functions of MeshNavigationServer creating them did not override the ones of Move Base Flex. No change in behavior

3.1.1 (2026-12-29)
------------------

3.1.0 (2026-12-29)
------------------
* Rename headers from .h to .hpp. The old .h headers are removed
* Require Move Base Flex >= 1.3.0
* Add plugin factory to load simple and mesh plugins
* Support Humble, Jazzy and Lyrical

3.0.1 (2026-08-15)
------------------
* Update maintainer information
* Use lvr2 cmake targets

3.0.0 (2025-09-10)
------------------
* Multi-threaded executor

2.0.1 (2025-08-11)
------------------
* Bug fixes and cleanup since initial ROS 2 port

2.0.0 (2024-05-15)
------------------
* port package to ROS2

1.0.1 (2021-10-27)
------------------

1.0.0 (2020-12-16)
------------------
* Initial release
