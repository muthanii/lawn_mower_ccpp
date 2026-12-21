# Changes from version 2 (for the Preprints.org new-version form)

Version 3 rebuilds the evaluation around a controlled comparison with Xie et al. (2024).

- Both methods now use the same cells: the fewest-lanes decomposition direction, the same lanes, transitions, evaluation budget and seeds. On this comparison our planner uses 2.1% less energy on the full path (lower in 69 of 70 cases). Version 2 led with a 10.3% saving, most of which came from the decomposition direction rather than from our method.
- The test set grows from 10 lawns to 70 cases (10 lawns at 7 rotations), plus 20 lawns with the sizes and obstacle counts of the maps of Xie et al.
- Every metric now includes one trimmed contour pass around each boundary and obstacle. Coverage is reported with and without these passes and is never 100%.
- A three-step breakdown separates the gains of the decomposition direction, the exact choice of cell variants and the energy objective.
- A ROS 2 and Gazebo simulation shows that the robot can follow the plans, with a 95th-percentile cross-track error of at most 3.2 cm.
- The text is rewritten and reformatted to the Springer Nature journal template.
