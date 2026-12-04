# JTAC repository instructions

This is the independent JTAC development repository. Treat its source and Git
history as authoritative for new work; the import manifest records provenance.

- Do not add source, install-prefix, symlink, submodule or Git-object dependencies
  on the former full-robot workspace. System ROS dependencies remain valid for
  the ROS build until the decoupling plan is complete.
- Keep algorithm implementations single-sourced in `src/`. The unified package
  entry (`src/moon_jtac_controller`, `JTAC_BUILD_ROS=OFF`) compiles those same
  sources; do not add a second build entry or copy a second algorithm.
- Read the root README for current validation commands. The package README and
  migrated execution checklist retain some full-robot historical context;
  full-robot/MoveIt tests are external integration, not repository prerequisites.
- Preserve command-write/commit ordering, same-cycle stopping fallback,
  independent wrench-filter commits, goal identity and lifecycle rules during
  refactoring. Use the detailed checklist under `src/moon_jtac_controller/docs/`.
- Keep production behavior changes separate from source relocation and ROS
  adaptation. Record known failures without silently deleting their coverage.
- Run the affected regression tests. For a repository-boundary or build change,
  use `bash tools/verify_ros.sh` and `bash tools/verify_portable.sh` as appropriate;
  record actual results and test scope under `validation/`.
- Do not label the full JTAC core ROS-free until its source, transitive build
  dependencies, tests and installed consumer all work without ROS.
