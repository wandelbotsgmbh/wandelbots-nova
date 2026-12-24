# Spec Delta

## Purpose

Lets a NOVA program declare a typed result and deliver it to whoever started
the run, so NOVA and NovaFlow can show it, wire it and type-check it.

## ADDED Requirements

### Requirement: Output schema from the return type
A program SHALL publish an output schema derived from its return annotation.
The schema SHALL be a JSON object schema, or absent when the program returns
nothing.

#### Scenario: Model return type
- **WHEN** a program is annotated `-> PickResult` where `PickResult` is a Pydantic model
- **THEN** its output schema is the JSON schema of `PickResult`

#### Scenario: Scalar return type
- **WHEN** a program is annotated `-> float`
- **THEN** its output schema is an object with one required property `result` of type number

#### Scenario: No return value
- **WHEN** a program has no return annotation or is annotated `-> None`
- **THEN** it publishes no output schema

#### Scenario: Existing schema field unchanged
- **WHEN** a program is annotated `-> float`
- **THEN** the existing `output_schema` attribute of the SDK program still equals `{"type": "number"}`

### Requirement: Pose fields use the NOVA API Pose schema
For every field typed `nova.types.Pose`, the input and output schemas SHALL
describe the pose in its wire format, like the NOVA API `Pose`: position and
orientation as arrays of three numbers.

#### Scenario: Output with a pose
- **WHEN** a program returns a model with a field `grasp_pose: nova.types.Pose`
- **THEN** the output schema describes `grasp_pose` with the NOVA API `Pose` schema
- **AND** the serialized value validates against the NOVA API `Pose`

#### Scenario: Input with a pose
- **WHEN** a program takes a parameter `approach: nova.types.Pose`
- **THEN** a value that conforms to its input schema validates as `nova.types.Pose`

### Requirement: Return value captured as run output
When a program completes, the run SHALL record its return value as a JSON
object that follows the output schema rules: a model is dumped, and a scalar
is wrapped as `{"result": value}`.

#### Scenario: Model returned
- **WHEN** a program annotated `-> PickResult` returns `PickResult(picked=True, ...)`
- **THEN** the run output equals the JSON dump of that model

#### Scenario: Scalar returned
- **WHEN** a program annotated `-> float` returns `3.5`
- **THEN** the run output is `{"result": 3.5}`

#### Scenario: Nothing returned
- **WHEN** a program annotated `-> None` completes
- **THEN** the run has no output

#### Scenario: Wandelscript runs unchanged
- **WHEN** a Wandelscript program completes
- **THEN** its variable store is still reported as before and the run has no output

### Requirement: Invalid return value fails the run
A run whose return value does not validate against the program's return type
SHALL end in state FAILED with an error that names output validation.

#### Scenario: Wrong type returned
- **WHEN** a program annotated `-> PickResult` returns a string
- **THEN** the run ends FAILED and the error mentions output validation

### Requirement: Output size limit
A run output larger than 128 KiB serialized SHALL fail the run instead of
being published, with an error telling the author to return a reference to
stored data instead.

#### Scenario: Oversized output
- **WHEN** a program returns a value whose JSON is larger than 128 KiB
- **THEN** the run ends FAILED with an error that asks for an object-store reference
- **AND** no run event carries the oversized value

### Requirement: Output on the terminal run event
The run event published on `nova.v2.cells.{cell}.programs` SHALL carry an
optional `output` field. It SHALL be set only when the state is COMPLETED,
and be null or absent otherwise. Consumers that do not know the field SHALL
keep working.

#### Scenario: Completed run
- **WHEN** a program completes with output `{"picked": true}`
- **THEN** the COMPLETED run event carries `output: {"picked": true}`

#### Scenario: Other states
- **WHEN** a run event with state RUNNING, FAILED or STOPPED is published
- **THEN** its `output` is null or absent

#### Scenario: Older consumer
- **WHEN** a consumer built against the event schema without `output` reads a COMPLETED event
- **THEN** it parses the event without error

### Requirement: Output schema in the program store and APIs
A NOVAx app SHALL write each program's output schema to the cell's program
store. The NOVAx program endpoints and NOVA's Program API
(`/api/v2/experimental/cells/{cell}/programs`) SHALL return it as
`output_schema`.

#### Scenario: NOVA lists programs
- **WHEN** a client lists programs through NOVA's Program API
- **THEN** each program with a return type has an `output_schema`

#### Scenario: Older store readers
- **WHEN** a reader that does not know `output_schema` reads a store entry
- **THEN** it still parses the program and ignores the extra field
