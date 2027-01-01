# Examples

These programs use the public Python API and require no plotting packages.

Install the project from this checkout using the [development setup](../docs/development.md),
then run an example with `uv run --locked python examples/<name>.py`.

| Example | What it demonstrates |
| --- | --- |
| [first_order.py](first_order.py) | Closed-loop feedback on a first-order plant |
| [profile.py](profile.py) | Motion profile tracking |
| [output_slew.py](output_slew.py) | Asymmetric command rate limiting |
| [feedforward.py](feedforward.py) | Profile tracking with nominal inverse-model feedforward |
| [control_terms.py](control_terms.py) | Anti-windup comparison using actual P/I/D/FF terms |

## Export control terms

```sh
uv run --locked python examples/control_terms.py --csv > control_terms.csv
```

The CSV can be opened in a spreadsheet or plotted in a notebook. See
[Usage: inspecting the actual control terms](../docs/usage.md#inspecting-the-actual-control-terms)
for a plotting snippet.
