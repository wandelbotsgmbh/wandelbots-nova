# Spec Delta

## Purpose

Gives a program pause points and progress reports that a host such as
NovaFlow can act on, while the same program runs unchanged under plain NOVA.

## ADDED Requirements

### Requirement: Pause point without a host
`await ctx.checkpoint()` SHALL return promptly when no host is listening for
the program's pause points.

#### Scenario: Run started from NOVA
- **WHEN** a program started from the NOVA frontend calls `ctx.checkpoint()`
- **THEN** the call returns within one second and the program continues

### Requirement: Pause point with a host
When a host listens for the program's pause points, `await ctx.checkpoint()`
SHALL block while the host holds the run and return once the host releases
it.

#### Scenario: Paused run
- **WHEN** a host holds the run and the program calls `ctx.checkpoint()`
- **THEN** the call blocks until the host releases the run, then returns

#### Scenario: Not paused
- **WHEN** a host listens but does not hold the run
- **THEN** `ctx.checkpoint()` returns without waiting

### Requirement: Host loss does not block a program
If the host stops answering while a program waits at a pause point, the
program SHALL continue after a bounded time instead of waiting forever.

#### Scenario: Host gone during a pause
- **WHEN** a program waits in `ctx.checkpoint()` and the host process exits
- **THEN** the call returns within the documented bound and the program continues

### Requirement: Stopping a paused program
Stopping a program that waits at a pause point SHALL end the run as STOPPED.

#### Scenario: Stop while paused
- **WHEN** a program waits in `ctx.checkpoint()` and a client stops the program
- **THEN** the run ends STOPPED

### Requirement: Progress reports
`await ctx.report_progress(index, message)` SHALL publish a progress event
for the run. A report SHALL never fail the program, with or without a host.

#### Scenario: Progress without a host
- **WHEN** a program started from NOVA calls `ctx.report_progress(2, "placing")`
- **THEN** the call returns and the program continues

#### Scenario: Progress with a host
- **WHEN** a host listens and a program calls `ctx.report_progress(2, "placing")`
- **THEN** the host receives index 2 and message "placing" for that run

### Requirement: Published contract
The pause point and progress messages SHALL be documented in NOVA's AsyncAPI
next to the program run event, with their subjects and payloads, so any host
can implement them.

#### Scenario: Host built from the API docs
- **WHEN** a developer reads NOVA's AsyncAPI for programs
- **THEN** it describes the pause point request and reply and the progress event, with subject and payload
