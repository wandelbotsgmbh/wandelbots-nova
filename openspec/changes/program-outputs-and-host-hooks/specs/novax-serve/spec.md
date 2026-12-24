# Spec Delta

## Purpose

Lets a NOVAx app start from one command, so an app consists of its programs,
dependencies and NOVA manifest without its own server entry point.

## ADDED Requirements

### Requirement: Serve command
The SDK SHALL provide `novax serve`, which starts a NOVAx app that serves the
programs found in a programs directory (default `programs`).

#### Scenario: Minimal app
- **WHEN** a project contains `programs/` with one `@nova.program` and its container runs `novax serve`
- **THEN** the app starts, registers the program in the cell's program store, and NOVA lists it

### Requirement: Configuration from the environment
`novax serve` SHALL read the NOVA API address, cell name and base path from
the environment variables NOVA sets for an app, and serve a `static/`
directory when present.

#### Scenario: Installed in a cell
- **WHEN** the app is installed with `nova app install` and NOVA sets `NOVA_API`, `CELL_NAME` and `BASE_PATH`
- **THEN** the app serves its programs under `BASE_PATH` for that cell

### Requirement: Slim scaffold
The app scaffold SHALL start with `novax serve` and SHALL NOT contain an
app-specific server entry point or program registration module.

#### Scenario: New app from the example
- **WHEN** a developer copies `examples/your-nova-app`
- **THEN** its Dockerfile ends in `novax serve` and the project has no `__main__.py` or `register_programs.py`
