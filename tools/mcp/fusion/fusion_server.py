"""MCP server that gives Claude full read/write access to the active Fusion 360 design.

It talks to the FusionMCPBridge add-in over 127.0.0.1 with the shared token.
Requires: pip install "mcp<2"
"""

import json
import os
import socket

from mcp.server.fastmcp import FastMCP

HOST = "127.0.0.1"
PORT = 47831
TOKEN_PATH = os.path.join(os.environ.get("APPDATA", os.path.expanduser("~")), "FusionMCPBridge", "token.txt")

mcp = FastMCP("fusion")


def _call(op, **args):
    if not os.path.exists(TOKEN_PATH):
        return {"ok": False, "error": "No token file. Start the FusionMCPBridge add-in in Fusion first."}
    with open(TOKEN_PATH) as f:
        token = f.read().strip()
    payload = json.dumps({"token": token, "op": op, "args": args}) + "\n"
    try:
        with socket.create_connection((HOST, PORT), timeout=150) as s:
            s.sendall(payload.encode("utf-8"))
            s.shutdown(socket.SHUT_WR)
            data = b""
            while not data.endswith(b"\n"):
                chunk = s.recv(65536)
                if not chunk:
                    break
                data += chunk
    except OSError as e:
        return {"ok": False, "error": "Cannot reach Fusion bridge (%s). Is Fusion open with the add-in running?" % e}
    return json.loads(data.decode("utf-8") or "{}")


@mcp.tool()
def fusion_ping() -> dict:
    """Check the bridge is running. Returns Fusion version and active document name."""
    return _call("ping")


@mcp.tool()
def fusion_list_bodies() -> dict:
    """List every body in the active design with its component and volume (cm^3)."""
    return _call("list_bodies")


@mcp.tool()
def fusion_list_parameters() -> dict:
    """List user parameters (name, expression, value, unit) of the active design."""
    return _call("list_parameters")


@mcp.tool()
def fusion_set_parameter(name: str, expression: str) -> dict:
    """Change a user parameter. expression is a Fusion expression such as '25 mm' or '2 * wall'."""
    return _call("set_parameter", name=name, expression=expression)


@mcp.tool()
def fusion_export(format: str, path: str) -> dict:
    """Export the active design. format: 'step', 'stl' or 'f3d'. path: absolute file path."""
    return _call("export", format=format, path=path)


@mcp.tool()
def fusion_save_document(comment: str = "Saved by Claude") -> dict:
    """Save the active Fusion document."""
    return _call("save_document", comment=comment)


@mcp.tool()
def fusion_run_script(code: str) -> dict:
    """Run arbitrary Python inside Fusion with `adsk`, `app`, `ui`, `design` available.
    Assign the value to return to `result`. Full write access: it can change or delete geometry."""
    return _call("run_script", code=code)


if __name__ == "__main__":
    mcp.run()
