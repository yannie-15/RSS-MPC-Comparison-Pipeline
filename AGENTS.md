# RSS controller development

- Document the current implementation only. Keep the README, guides, examples and commit messages focused on what the code does, how to use it and how to interpret its output.
- Keep the C++ examples consistent with the planner interfaces. P6 tracks world pose and V3 tracks body velocity. Controls are body velocity increments.
- Use a 20-step horizon, two RSS rounds and HPIPM SPEED_ABS by default. Use the selected HPIPM mode's native parameters and the generic BLASFEO target.
- Initialize each MPC step with zero increments. Update the anchor with the finite control sequence from the preceding round. Return only the requested final round. Preserve HPIPM status and report unavailable numerical output explicitly.
- Keep wheel speed, steering and dynamics constraints in the optimization model. Distinguish finite numerical output from convergence and physical feasibility. Report actuator statistics offline. Hardware deployment requires independent validation.
- Keep task cost, RSS regularization and the native objective separate. Preserve failure records and mark unevaluated diagnostics as unavailable.
- Build with CMake and run CTest plus the position and velocity examples before publishing. Keep generated builds, simulation outputs, experiment archives and local paths out of the source tree.
