# Application entry points

Each file defines a separate `app_main`; CMake selects exactly one.

| File | Responsibility |
|---|---|
| `vehicle_main.cpp` | Create queues/tasks, select drive mode, monitor feedback, send motor commands, and report faults |
| `rc_monitor.cpp` | Read SBUS and print receiver-only diagnostics |
| `bms_monitor.cpp` | Receive battery CAN frames, run BmsInterface, and print raw/decoded diagnostics |

The vehicle application owns CAN instances and task/queue lifetimes. One task
consumes each CAN receive queue. Battery status crosses tasks as a copied
snapshot; the decoder's internal pointer must not be shared without protection.

The normal entry point still contains supervision, motor-feedback age tracking,
and NUC packet parsing. CubeMars byte decoding lives in its protocol module. Those are future extraction candidates. This cleanup
moves files without changing the state machine or wire formats.

See [build commands](../../README.md) and [operation](../../docs/DRIVING.md).
