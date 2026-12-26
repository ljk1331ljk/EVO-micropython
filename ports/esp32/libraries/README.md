# Libraries for the EvoX1EV2

Python files that a program imports only when it needs them. They are not part of
the firmware, so they change without a new firmware release. They need EVO
MicroPython 2.0.0 or newer. `EvoVirtualController` also needs firmware whose
`HELLO_ACK` has `"program_input": true`.

| File | Gives | Example |
| --- | --- | --- |
| `evo_mecanum.py` | `EvoMecanum`, four-wheel mecanum drive | `examples/mecanum_test.py` |
| `evo_line.py` | `EvoLineTrace`, line tracing with two colour sensors | `examples/line_test.py` |
| `EvoVirtualController.py` | `EvoVirtualController`, EvoStudio's on-screen controller, on any Evo board | see `boards/EVOX1EV2/board.md` |

Upload the library to the board beside the program that uses it, and import it
**after** `from evo import *`:

```python
from evo import *
from evo_mecanum import EvoMecanum
from evo_line import EvoLineTrace
```

The X1E and X1P have both built in and do not need these files.

Both work with `run_task()` and `multitask()`: inside them, `await` the moves.

## Differences from the X1E and X1P

Mecanum:

- `move()`, `moveSpeed()`, `moveDegrees()` and `moveTime()` take **deg/s**, not
  power. `movePower()` takes power.
- `setAcceleration()` and `setDeceleration()` are in deg/s^2 (700 and 550 to
  start with). The ramps are always S-curves.
- `setStartSpeed()`, `setEndSpeed()` and `setSyncPID()` are accepted and do
  nothing.
- The controller holds the two front wheels in step, and the two rear wheels.
  Front and rear get the same timing but are not corrected against each other.

Line tracing:

- The calls, the power units and the PID terms are the same. The correction is
  updated 100 times a second, which is how often the motors are written, so PID
  values from an X1E may need a little tuning.
