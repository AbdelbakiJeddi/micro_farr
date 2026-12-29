# System diagrams

One diagram per question. Each exists as SVG (scales, small) and PNG (view anywhere).

| File | Question it answers |
|---|---|
| [`01-task-table`](01-task-table.svg) | What tasks exist, and how is each one set up? |
| [`02-data-flow`](02-data-flow.svg) | Who talks to whom, and through what? |
| [`03-one-cycle`](03-one-cycle.svg) | What happens in one cycle, in time order? |
| [`04-timing`](04-timing.svg) | What runs when, and what takes over from what? |
| [`05-app-states`](05-app-states.svg) | Which states can the app task be in? |

The summary sheet is [`../system-overview.svg`](../system-overview.svg).

## Regenerating

The diagrams are drawn by a script, so do not edit the SVG by hand:

```sh
python3 docs/diagrams/tools/make_diagrams.py --png   # drop --png if cairosvg is not installed
```

Standard library only, apart from `cairosvg` for the PNG step.

## Where the facts come from

- **Priorities, cores, stacks, queue lengths, timeouts**: `main/app_config.h` and `main/app_ipc.c`.
  Change them there first, then in the script.
- **State transitions**: the `ST_*` values returned in `main/app/state_*.c`, and the trigger
  wording in [`../architecture.md`](../architecture.md).
- **Timings in `04-timing`**: illustrative only, not measured on the robot.
- **Inferred, not read in code**: the one-line description of TUNER, and "the saved map is
  untouched" under FAULT (both taken from `architecture.md` and config comments).
