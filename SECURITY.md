# Trust boundaries

Parsing and checking a definition does not execute provider code. Use these operations for previews. Keep native execution disabled for untrusted definitions.

The native flag authorizes arbitrary local code execution. Loading a library can run constructors before version checks. An ABI number cannot verify function signatures, pointer safety, or read-only behavior. Trust the provider, its dependencies, the loader environment and the directory containing the files. File checks cannot prevent concurrent replacement.

Use an unprivileged account. Keep credentials and unrelated devices out of the process. When integrating with a UI, run the CLI as a separate process with resource limits and an external deadline. A process boundary alone does not sandbox a library. Use recorded data or a synthetic provider in CI.

To report a vulnerability, contact the repository owner privately with a minimal synthetic reproduction. Exclude credentials, proprietary SDKs and device addresses.

## Worker and motion limits

The CLI bounds the direct worker lifetime to eight seconds. A crash, late response or invalid result fails the request. The child inherits the caller's privileges and environment. This provides crash containment, not an OS sandbox. Providers must not spawn persistent processes. Killing a worker cannot retract a command already sent to a controller.

The example device has no hardware access. The reference implementation has no emergency stop, collision checking, ownership service or independent feedback monitor. Its range and speed checks apply to requested trajectories. Physical enforcement, stale-state rejection, independent watchdogs and fail-safe stopping belong to the integrating controller. Treat a failed move as an unknown state.
