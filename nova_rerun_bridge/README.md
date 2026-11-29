# Nova Rerun Bridge

A visualization extension for [wandelbots-nova](https://github.com/wandelbotsgmbh/wandelbots-nova) that enables real-time 3D visualization of robot trajectories using [rerun.io](https://rerun.io).

[402951223-ab527bc4-720a-41f2-9499-54d6ed027163.webm](https://github.com/user-attachments/assets/b75f54d5-ce39-42ad-96b5-2fdefc780fa1)

Upgrading from an older version? See [MIGRATION.md](MIGRATION.md).

## Prerequisites

- A running Nova instance (get access at [wandelbots.com](https://www.wandelbots.com/))
- [wandelbots-nova](https://pypi.org/project/wandelbots-nova/) Python package
- Valid Nova API credentials

## 🚀 Quick Start

Check out the [minimal example](https://github.com/wandelbotsgmbh/nova-rerun-bridge/tree/main/minimal_example):

```bash
# Add the package to your pyproject.toml
wandelbots-nova = { version = ">=0.12", extras = ["nova-rerun-bridge"] }
```

```bash
# Add credentials and instance to .env file
NOVA_API="https://your-instance.wandelbots.io"
NOVA_ACCESS_TOKEN="your-access-token"
```

```python
from nova_rerun_bridge import NovaRerunBridge
from nova import Nova, NovaConfig

# Connect to your Nova instance (or use .env file)
nova = Nova(
    config=NovaConfig(host="https://your-instance.wandelbots.io", access_token="your-access-token")
)
bridge = NovaRerunBridge(nova)

# Setup visualization
await bridge.setup_blueprint()

# Log a trajectory
await bridge.log_trajectory(joint_trajectory, tcp, motion_group)
```

## 📡 Choose where the visualization goes

Without further arguments the bridge sets up the connection itself: it saves
to `nova.rrd` behind the VS Code proxy and otherwise spawns a local viewer (not
in CI, unless `NOVA_RERUN_SPAWN=1`). To send it somewhere else, such as the
Rerun app in your cell, another Rerun instance, a file or memory, create a
[recording stream](https://rerun.io/docs/reference/sdk/operating-modes) and pass
it in:

```python
import rerun as rr

recording = rr.RecordingStream("my-app")
# or recording.save(...), .spawn(), .memory_recording()
recording.connect_grpc("rerun+http://rerun-host:9876/proxy")

bridge = NovaRerunBridge(nova, recording=recording)


# The same for a program
@nova.program(viewer=nova.viewers.Rerun(recording=recording))
async def main(ctx: nova.ProgramContext): ...
```

Everything the bridge logs, its log lines included, then goes into that stream
and nowhere else. The stream stays yours: the bridge doesn't make it the global
recording, connects nothing else and leaves it open when it closes. Log your own
entities with `rr.log(..., recording=recording)`. `recording_id` (bridge) and
`application_id` (viewer) can't be combined with `recording`, and `spawn` is
ignored then. A viewer with a recording also visualizes runs started through
the operator, which a viewer without one skips.

# ✨ Features

- 🤖 Real-time 3D robot visualization (see a [list](https://wandelbotsgmbh.github.io/wandelbots-js-react-components/?path=/story/3d-view-robot-supported-models) of supported robots)
- 🎯 Trajectory playback and analysis
- 💥 Collision scene visualization
- ⏱️ Motion timing analysis
- 🔄 Continuous monitoring mode

## 🦾 How a robot is rendered

The bridge ships no robot meshes. For every controller it renders, it asks the
Nova API what that robot is and lets `nova2urdf` turn the answer into a URDF
package:

```text
Nova API                    URDF package (cached per robot)
  DH parameters      ──►      <controller>.urdf      links, joints, joint limits
  mounting                    visual/                the model's meshes
  every TCP                   collision/             collision hulls and volumes
  collision model             motion_groups.json     joint names per motion group
```

Rerun reads URDF natively, so the geometry and the link tree are logged once and
a pose after that costs one transform per joint. `motion_groups.json` is what
lets the bridge drive the right joints when the API splits one robot across
several motion groups.

The export is cached, keyed by everything it bakes in: the motion group
descriptions, the cell's stored tool colliders, any `tcp_tools` mesh and the
`nova2urdf` version. Change one of those and the next run exports again instead
of rendering a stale robot. To use an export of your own, point
`NOVA_URDF_EXPORT_DIR` at the directory that holds it.

The URDF also carries a frame per TCP, which is how a mesh passed to
`Rerun(tcp_tools=...)` rides the arm, and a `<collision>` element for each of
the model's own hulls, the cell's tool colliders and the safety controller's
volumes. The bridge draws those itself, see-through and one colour per kind, so
the robot's own material stays as the model made it. See `scene_colors.py` for
the colours and [MIGRATION.md](MIGRATION.md) for the switches.

## 💻 Usage Examples

The python library can be used to feed data to the rerun desktop app. The library is built on top of the nova python library and provides a simple interface to feed data to the rerun desktop app. See the [minimal example](https://github.com/wandelbotsgmbh/nova-rerun-bridge/tree/main/minimal_example) on how to use the library.

### Basic Motion Logging

```python
# Log simple motion
await bridge.log_trajectory(joint_trajectory, tcp, motion_group)
```

### Collision Scene Visualization

```python
# Log collision scenes
await bridge.log_collision_setups()
```

### Stream current robot state

```python
# Start streaming robot state
await bridge.start_streaming(motion_group)

# Stop streaming all robot states
await bridge.stop_streaming()
```

### Log Actions

```python
# Log planned actions
await bridge.log_actions(actions)
```

## Setup

Adjust the `NOVA_API` and `NOVA_ACCESS_TOKEN` in the `.env` file to your instance URL (e.g. `https://unzhoume.instance.wandelbots.io`) and access token. You can find the access token in the developer portal.

## 📚 More Examples

Check out our [example repository](https://github.com/wandelbotsgmbh/nova-rerun-bridge/tree/main/nova_rerun_bridge/examples) for more detailed examples.

## ⚙️ Configuration

The bridge can be configured through environment variables:

- RECORDING_INTERVAL: Set visualization update interval (default: 0.1s)
- NOVA_URDF_EXPORT_DIR: Render robots from a URDF export of your own instead of
  exporting on demand (see [How a robot is rendered](#-how-a-robot-is-rendered))

### Tools

Code formatting and linting is done with [ruff]

```bash
uv run ruff check scripts/. --fix
uv run ruff format
```

### Build

To build the package locally, run the following command

```bash
uv build
```

This will create a dist/ directory with the built package (.tar.gz and .whl files).

#### Install a Development Branch

```
nova-rerun-bridge = { git = "https://github.com/wandelbotsgmbh/nova-rerun-bridge.git", branch = "feature/branchname" }
```

# Run as Nova App

The easiest way to try it out is to install the app on your nova instance. Use the nova cli tool and run:

```bash
nova catalog install rerun
nova catalog install nova-rerun-bridge
```

The nova rerun bridge will be installed on your nova instance and automatically collect all planned motions (see `nova_rerun_bridge/polling/populate.py`). If you click on the rerun bridge app, it will start a download of a nova.rrd file. You can open this file with the rerun desktop app or the installed rerun app on the ipc and see the visualization.

## Development

### Deploy on local instance

- use the kubeconfig from your nova instance and run `export KUBECONFIG=kubeconfig`

- you can use [skaffold](https://skaffold.dev/) to build the image and change the deployment

```bash
skaffold dev --cleanup=false --status-check=false
```

## 📝 License

This project is licensed under the Apache 2.0 License - see the LICENSE file for details.
