# Provenance

The code in this package is new code under the Apache-2.0 license in
`LICENSE`. `MapProgressChecker` subclasses Nav2's `SimpleProgressChecker`
(`nav2_controller`, Apache-2.0) and uses its parameters; Nav2's code is not
copied here. `MapGoalChecker` implements `nav2_core::GoalChecker` itself, with the parameter
names of Nav2's `SimpleGoalChecker`.
