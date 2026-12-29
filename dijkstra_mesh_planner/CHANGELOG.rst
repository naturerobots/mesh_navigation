^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package dijkstra_mesh_planner
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

3.1.1 (2026-12-29)
------------------
* Find start and goal via the closest surface point instead of the closest vertex
* Pick start and goal vertices that are below the cost limit
* Reject start and goal poses that are more than 0.4 m away from the mesh
* Fix swapped INVALID_START and INVALID_GOAL results

3.1.0 (2026-12-29)
------------------
* Rename headers from .h to .hpp. The old .h headers are removed
* Require Move Base Flex >= 1.3.0
* Support Humble, Jazzy and Lyrical

3.0.1 (2026-08-15)
------------------
* Update maintainer information
* Use lvr2 cmake targets

3.0.0 (2025-09-10)
------------------
* Cost-aware planning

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
