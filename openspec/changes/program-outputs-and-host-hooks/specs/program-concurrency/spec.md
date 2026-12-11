# Spec Delta

## Purpose

Defines which runs of one NOVAx app's programs may run at the same time, so
NovaFlow can run different programs of one app in parallel branches.

## ADDED Requirements

### Requirement: Different programs run in parallel
A NOVAx app SHALL run different programs at the same time. Each run SHALL
have its own run id, state, run events and output.

#### Scenario: Two programs at once
- **WHEN** program `pick` is running and a client starts program `place` of the same app
- **THEN** both runs proceed and each reaches its own terminal state with its own output

### Requirement: One run per program
A NOVAx app SHALL reject starting a program that is already running, with an
error that says the program is already running. NOVA's stop endpoint
addresses a program, not a run, so two runs of one program could not be
stopped separately.

#### Scenario: Same program twice
- **WHEN** program `pick` is running and a client starts `pick` again
- **THEN** the start is rejected with a "program already running" error
- **AND** the first run continues

### Requirement: Stop affects only the named program
Stopping a program SHALL stop only that program's run.

#### Scenario: Stop one of two
- **WHEN** `pick` and `place` are running and a client stops `pick`
- **THEN** `pick` ends STOPPED and `place` keeps running

### Requirement: App shutdown stops all runs
When a NOVAx app shuts down, it SHALL stop every running program.

#### Scenario: Shutdown with two runs
- **WHEN** the app shuts down while `pick` and `place` are running
- **THEN** both runs end STOPPED before the app exits
