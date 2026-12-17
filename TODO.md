# Open work

This is an **open-work list**, not a changelog, in talOS's entry form
(`**ID — the problem, in one line.**` then what is wrong and where, with the
evidence, and `Close when:` the acceptance check).

- [ ] **R25-1 — `reefscape_2025` MuJoCo field, rules, and Team 2910-style robot model are not authored yet.** M1 establishes the repository skeleton and pins; M2 delivers `main_processor/simulation/reefscape_2025/` and `main_processor/configuration/mujoco/`. Close when: `field_test`, `field_gltf_test`, `rules_test`, and `robot_model_audit_test` pass.
- [ ] **R25-2 — Robot subsystem nodes and configurations are not added yet.** M3 delivers `elevator`, `wrist`, `end_effector`, `coral_intake`, `superstructure`, standard nodes, and `main_processor/configuration/*.toml`. Close when: all node unit tests and configuration graph tests pass.
- [ ] **R25-3 — Superstructure collision-avoidance and beam-break contract tests are pending M3.** `REQ-SAFE-50` (superstructure transit/handoff/intake-deploy guard) and `REQ-CONTRACT-47` (beam-break validity gating) will be verified by `//main_processor/superstructure` and `//main_processor/end_effector` / `coral_intake` tests in M3. Close when: those tests are tagged with `REQ-SAFE-50` and `REQ-CONTRACT-47` and pass.
- [ ] **R25-4 — Autonomous latch and start-pose tolerance tests are pending M3.** `REQ-SAFE-33` and `REQ-SAFE-34` will be verified by `//main_processor/autonomous` tests in M3. Close when: autonomous unit/component tests tagged `REQ-SAFE-33` and `REQ-SAFE-34` pass.
- [ ] **R25-5 — Vision camera timestamping and end-to-end simulation acceptance tests are pending M3/M5.** `REQ-CONTRACT-27` and `REQ-DEV-11` will be verified by `//main_processor/vision` in M3, and C1–C5 across T0/T1 by `//main_processor/simulation:sim_acceptance_test` in M5. Close when: vision tests and `sim_acceptance_test` pass across T0 and T1.
