# Contributing

## Ground rules

- **Nothing in the decision path may depend on a peripheral.** New logic goes
  behind the `hal/hal.h` seam so it stays host-testable.
- **No dynamic allocation.** All Kalman/matrix routines take caller storage.
- **Every new detector or filter ships with a test.** Detectors are pure
  functions of a snapshot; test them in isolation in `tests/`.
- **Tuning lives in `ras_config.h`.** Don't bury constants in logic files.

## Building

```bash
make test        # host unit + integration tests (must pass, -Werror)
make run-sil     # end-to-end scenario
make firmware    # cross-compile (needs arm-none-eabi-gcc)
```

## Style

- C11, freestanding-friendly. Warnings are errors on the host build
  (`-Wall -Wextra -Werror -Wconversion -Wshadow`).
- Fixed-width integer types, explicit unit suffixes in names/comments, SI units
  in interfaces unless the name says otherwise.
- Comments explain *why*, not *what*; match the density of the surrounding code.

## Adding a hazard detector

1. Add thresholds to `ras_config.h`.
2. Implement `hz_detect_*()` as a pure function in `hazard_fsm.c` and declare it
   in the header.
3. Wire it into `hazard_fsm_step()` and, if it needs priority, into
   `k_priority[]`.
4. Add unit tests covering the WARNING and CRITICAL boundaries and at least one
   negative case.
5. Update `docs/SAFETY.md`.
