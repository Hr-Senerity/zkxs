# CostAwareSmac2D

> `ros2 launch track_launch navigation.launch.py`

The default `GridBased` plugin delegates path search to the pinned Jazzy SmacPlanner2D. Pass `planner:=smac_2d` to select the official planner under the same ID. Nav2's costmaps and the planner's goal tolerance and final orientation rules apply.

The plugin uses the remaining `GridBased.max_planning_time` for one smoothing pass and checks the resulting path against a copy of the official global costmap. It measures the highest cost and integrates cost-weighted length over the grid cells traversed by each segment. It keeps the original path if either measure increases, the proposal crosses a blocked or out-of-bounds cell, or the time budget expires. Unknown cells follow `GridBased.allow_unknown`. The optional comparison uses `GridBased.cost_travel_multiplier` as its cost weight.

The comparison policy is based on OmniFleet's `CostAwareSmac2D` at `319f607` (OmniFleet contributors, package declares MIT and Apache-2.0). The search and smoother are linked from Nav2 SmacPlanner2D at `58e4019` (Samsung Research America and Nav2 contributors, Apache-2.0). [OmniFleet source](https://github.com/TerryHank/omnifleet-Robot/blob/319f60731c273761580dec731bf7bb22f5518322/src/planning/omnifleet_planner/src/cost_aware_smac.cpp) · [Nav2 source](https://github.com/ros-navigation/navigation2/blob/58e4019eb149ed4387938d9cd13f38659b86f754/nav2_smac_planner/src/smac_planner_2d.cpp)
