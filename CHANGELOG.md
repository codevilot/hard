# Changelog

## 0.0.2

- Declare native lifecycle hooks, idle polling, fault labels and a separate power permission.
- Inspect external driver plans and request a ROS 2 SetBool driver transition.
- Accept hyphens in explicit joint names. See the [lifecycle guide](docs/lifecycle.md).

## 0.0.1

First source preview of the HARD definition language, parser and CLI.

- Validate a definition offline and read a recorded JSON frame in the declared joint order.
- Inspect ELF exports and exercise a synthetic C provider with bounded position commands.
- Read one TCP or UDP frame with the optional network feature and explicit runtime permission.
- Declare ROS 2 subscriptions, controller actions, motor feedback and cancellation on faults with the optional Linux transport.

Start with the [examples](examples/README.md). The format and native ABI are experimental. Review the [trust boundaries](SECURITY.md) before loading native code.
