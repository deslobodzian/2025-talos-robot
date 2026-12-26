# Open work

This is an **open-work list**, not a changelog, in talOS's entry form
(`**ID — the problem, in one line.**` then what is wrong and where, with the
evidence, and `Close when:` the acceptance check).

All M1–M5 milestone scaffolding, `reefscape_2025` field/rules/model audit,
robot subsystems, configuration, and simulation verification items (`R25-1`
through `R25-5`) are implemented.

**R25-6 — The arm and claw buses, the third roller motor and the CANranges await
commissioning.** `configuration/subsystems/{shoulder,extension,wrist,end_effector}.toml`
moved to `can_s2` and gained CAN IDs that no one has checked on a robot.
Close when: each device answers at its ID and the change carries a
`Commissioned-By:` line.

**R25-7 — The arm has two shoulder and two extension motors where 2910's had three
of each.** Swing and lift times in simulation are longer than the real robot's.
Close when: the third motors are configured, or the difference is accepted here.

**R25-8 — The robot scores and collects off its front only.** 2910's code also has
BACK poses, used to score without turning round.
Close when: the BACK poses are in `superstructure.toml` and
`full_game_test` scores L2 to L4 with them.

**R25-9 — A Coral from the Station is sometimes seated askew.** About 1 in 30 of
`reef_coral_cycle` runs then failed to release it at L4: the side wheels stalled. Not
seen in the 12 runs since the un-jam, the robot's stop at the Reef and the human
player's timing were corrected.
Close when: 60 consecutive runs score both Corals.

**R25-10 — `ground_coral_cycle` stops to lower the claw.** 2910 knock the Coral over
and lower onto it without stopping. Here that traps a still-tipping Coral under the
claw's guides about half the time, so the robot backs off 20 cm first.
Close when: a routine that lowers on the move scores 30 runs in a row.

**R25-11 — The vision library takes WPILib's 2025 tag layout to be field-centred.**
Tag 16 is at y = -3.8 mm, and one negative coordinate decides it. It also publishes in
the layout's own frame, so `vision/data/centre_field_layout.py` converts the file.
Close when: `vision` reads either origin and publishes field-centre poses.
