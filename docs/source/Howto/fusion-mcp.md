# Fusion designs for agents

Dr.QP's first design was made in Autodesk Fusion. Its parts are being rebuilt as Python code in
[`cad/`](https://github.com/Dr-QP/Dr.QP/tree/main/cad), and the Fusion design is a reference for
their dimensions. This page connects an agent to Fusion, so it can read that design at the source
instead of from an exported file.

## How it works

Fusion has a built-in MCP server. It only listens on the computer that Fusion runs on. When the agent
runs on another machine, such as a remote workspace, an SSH tunnel forwards port 27182 of that machine
to Fusion.

## Setup

1. In Fusion, open **Preferences > General > API** and turn on **Fusion MCP Server**. Keep the port at 27182.

2. On the computer with Fusion, open a tunnel to the machine the agent runs on. Skip this step when
   the agent runs on the same computer. For a Coder workspace:

   ```bash
   coder ssh -R 27182:127.0.0.1:27182 <workspace>
   ```

   For any other SSH host:

   ```bash
   ssh -R 27182:127.0.0.1:27182 <host>
   ```

3. In the shell that opens, add the server to Claude Code. This is needed once:

   ```bash
   claude mcp add --scope user --transport http fusion http://127.0.0.1:27182/mcp
   claude mcp list
   ```

   The list shows `fusion` as connected.

4. Start a new agent session. A session that was already running does not load the new tools.

Fusion and the tunnel have to stay open while the agent works.

The tunnel and `claude mcp add` must end in the environment the agent runs in. These steps do not cover
an agent inside this repository's dev container on an SSH host: the tunnel ends on the host, and the
container has its own `127.0.0.1`.

## Reading a design

The server has no tools for sketches or dimensions. The agent opens a document, then runs a Python
script that uses the Fusion API on it:

| Tool                 | Use                                                                     |
| -------------------- | ----------------------------------------------------------------------- |
| `fusion_mcp_read`    | Find documents and projects, search the API reference, take screenshots |
| `fusion_mcp_execute` | Open and close documents, and run scripts                               |
| `fusion_mcp_update`  | Undo and redo                                                           |

Rules for agents:

- Run every script with `readOnly` set to `true`. Fusion then rejects any change to the design.
- Never save a document. Close only the documents you opened, without saving. Leave a document that
  was already open as it is.
- Stay in the project the user named. The server shows every project of the account.
- Do not use `executeTextCommand`. The read-only check does not cover it.

This script prints the history and the size of each body. The API measures in centimeters, whatever
unit the document shows:

```python
import adsk.core
import adsk.fusion


def run(_context: str):
    design = adsk.fusion.Design.cast(adsk.core.Application.get().activeProduct)
    if design.designType == adsk.fusion.DesignTypes.ParametricDesignType:
        for parameter in design.allParameters:
            print(parameter.name, '=', parameter.expression)
        for index in range(design.timeline.count):
            print(design.timeline.item(index).name)
    for component in design.allComponents:
        for body in component.bRepBodies:
            box = body.boundingBox
            low, high = box.minPoint.asArray(), box.maxPoint.asArray()
            size = [round(10 * (b - a), 3) for a, b in zip(low, high)]
            print(component.name, body.name, size, 'mm')
```

A design without a history has no parameters or timeline, and asking for them fails. An imported solid
has a timeline without sketches. In both cases only the finished shape can be measured.

## Limits

- **No password:** while the tunnel is open, every program on the agent's machine can control Fusion
  with your permissions. Close the tunnel when the work is done.
- **License:** the server works on a Personal license, but Autodesk's pages do not say whether its
  terms allow other companies' AI tools there. Check the terms that apply to you.

Autodesk also offers
[a cloud server](https://help.autodesk.com/view/ADSKMCP/ENU/?guid=ADSKMCP_FusionComputeMcp_autodesk_fusion_compute_mcp_html)
that needs no running Fusion. It requires an active license and a Fusion Team hub. The
[documentation of the built-in server](https://help.autodesk.com/view/ADSKMCP/ENU/?guid=ADSKMCP_FusionDesktopMcp_connecting_to_the_fusion_mcp_server_html)
covers other clients.
