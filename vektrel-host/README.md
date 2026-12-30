# <img src="../docs/assets/icons/square-terminal.svg" width="24" height="24" style="vertical-align: middle;"> Vektrel Host

> [!IMPORTANT]
> The host is being rewritten in Rust. This Python implementation works today
> and is what the setup below describes, but it will be replaced, so
> requirements and commands here will change with the port. For the same
> reason its source is only lightly documented. The firmware and the protocol
> in [`docs/protocol.md`](../docs/protocol.md) are what the new host will be
> written against. See [Future work](../docs/future-work.md#port-the-host-to-rust).

The desktop controller for Vektrel: a Python, async terminal application
that converts G-code or SVG (via `vpype`) into motion commands and streams
them to [`vektrel-firmware`](../vektrel-firmware) over UART using a
credit-based flow-control protocol, keeping the firmware's motion buffer
fed without ever overrunning it.

## Requirements

- Python. [Download](https://www.python.org/downloads/) 3.12.3 or later recommended.
- uv
- vpype
- vpype-gcode

## Setup

### UV

Follow the installation instructions in the [uv documentation](https://docs.astral.sh/uv/getting-started/installation/#pypi)

### vpype

Install vpype following the official installation instructions for your
platform:

[Windows](https://vpype.readthedocs.io/en/latest/install.html#windows)  
[Linux](https://vpype.readthedocs.io/en/latest/install.html#linux)

For a CLI-only installation, vpype can also be installed with:

```bash
pipx install vpype
```

### vpype-gcode

`vpype-gcode` is a vpype plugin that adds G-code output support.

For a pipx-based vpype installation:

```bash
pipx inject vpype vpype-gcode
```

For a global or virtual-environment-based vpype installation:

```bash
pip install vpype-gcode
```

See the [vpype-gcode documentation](https://github.com/plottertools/vpype-gcode#defining-your-own-profiles)
for additional configuration options.

### Configuration

Vektrel uses a custom gwrite profile to generate G-code for the
machine.

Create or edit `~/.vpype.toml` and add the following profile:

```toml
[gwrite.your_profile]
document_start = """
M5
G28
G90
"""

segment_first = """
G01 X{x:.4f} Y{y:.4f}
M3
"""

segment = """
G01 X{x:.4f} Y{y:.4f}
"""

line_end = """
M5
"""

invert_y = true
```

The profile uses millimeters and does not specify a unit command in the
generated G-code.

In this configuration:

- `M3` moves the tool down.
- `M5` moves the tool up.
- `G28` homes the machine.
- `G90` selects absolute positioning.
- `invert_y` inverts the Y axis.

Additional `gwrite` profiles can be defined in `~/.vpype.toml` or in a
separate configuration file loaded with vpype's `--config` option.

## Run the Host

```bash
uv sync # once
uv run host
```
