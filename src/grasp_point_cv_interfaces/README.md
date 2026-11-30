# grasp_point_cv_interfaces

The `GetGraspCandidates` service of [grasp_point_cv](../grasp_point_cv/README.md).
The request is empty.
The response has `success`, `message`, the candidate poses (`geometry_msgs/PoseArray`, best first) and a score per candidate.
