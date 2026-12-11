^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package default_vehicle_description
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

26.1.0 (2026-12-11)
-------------------
* Merge pull request `#1938 <https://github.com/tier4/scenario_simulator_v2/issues/1938>`_ from tier4/feature/wo_fall_guard_separate_brake
  Add the `DELAY_STEER_ACC_GEARED_WO_FALL_GUARD_SEPARATE_BRAKE` vehicle model
* Merge branch 'develop' into perf/reduce-spline-calculations
* Merge branch 'develop' into perf/reduce-container-malloc
* Merge branch 'develop' into perf/remove-euclidean-distance-map
* Merge remote-tracking branch 'tier4/develop' into feature/wo_fall_guard_separate_brake
  # Conflicts:
  #	simulation/simple_sensor_simulator/src/vehicle_simulation/ego_entity_simulation.cpp
* Merge branch 'develop' into perf/conflicting-status-view
* feat(simple_sensor_simulator): follow simple_planning_simulator and add k_us to wo_fall_guard
* Contributors: Shota Minami, Tatsuya Yamasaki

26.0.0 (2026-12-01)
-------------------
* Align the version of default_vehicle_description with the other packages
  Co-Authored-By: Claude Fable 5.2 <noreply@anthropic.com>
* Merge branch 'develop' into fix/random-test-runner-localization-timeout
* Merge remote-tracking branch 'origin/develop' into feature/rviz/distance-display
* Merge remote-tracking branch 'origin/develop' into parameter_value_distribution_1
* Merge remote-tracking branch 'origin/develop' into perf/precompute-lanelet-topology
* Merge remote-tracking branch 'origin/develop' into perf/skip-distant-entity-collision-checks
* Merge remote-tracking branch 'origin/develop' into perf/share-entity-statuses
* Merge pull request `#1892 <https://github.com/tier4/scenario_simulator_v2/issues/1892>`_ from tier4/develop
  Sync `master` with `develop`
* Merge pull request `#1825 <https://github.com/tier4/scenario_simulator_v2/issues/1825>`_ from tier4/refactor/vehicle_model_param
  Create `default_vehicle_description` package to replace C++ hard-coded parameters
* Add the provenance of each value to the default vehicle parameter files
* Add default_vehicle_description package
* Contributors: Kotaro Yoshimoto, Tatsuya Yamasaki, abco20, yamacir-kit
