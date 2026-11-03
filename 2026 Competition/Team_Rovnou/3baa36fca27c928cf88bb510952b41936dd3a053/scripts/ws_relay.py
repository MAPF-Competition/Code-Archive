#!/usr/bin/env python3
"""TCP→WebSocket relay for lldb debug bridge.

Architecture:
  lldb (debug_bridge.py) → TCP localhost:8005 → this relay → WS localhost:8004 → LiveViz browser

Usage:
  uv run python scripts/ws_relay.py
  # or: python3 scripts/ws_relay.py  (if websockets installed)
"""

import asyncio
import json
import sys
import signal

try:
    import websockets
except ImportError:
    print("ERROR: websockets not installed. Run: pip install websockets==14.2",
          file=sys.stderr)
    sys.exit(1)

TCP_HOST = "127.0.0.1"
TCP_PORT = 8005
WS_HOST = "localhost"
WS_PORT = 8004

ws_clients: set = set()


async def ws_handler(websocket):
    """Handle WebSocket connections from LiveViz browser."""
    ws_clients.add(websocket)
    print(f"[ws_relay] Browser connected ({len(ws_clients)} clients)")
    try:
        async for _ in websocket:
            pass  # We only send to browser, not receive
    finally:
        ws_clients.discard(websocket)
        print(f"[ws_relay] Browser disconnected ({len(ws_clients)} clients)")


async def tcp_handler(reader: asyncio.StreamReader, writer: asyncio.StreamWriter):
    """Handle TCP connections from lldb debug_bridge.py."""
    addr = writer.get_extra_info("peername")
    print(f"[ws_relay] lldb connected from {addr}")
    buf = b""
    try:
        while True:
            data = await reader.read(65536)
            if not data:
                break
            buf += data
            # Process complete lines (ndjson: one JSON per line)
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                line_str = line.decode("utf-8", errors="replace").strip()
                if not line_str:
                    continue
                # Broadcast to all WebSocket clients
                if ws_clients:
                    await asyncio.gather(
                        *[ws.send(line_str) for ws in list(ws_clients)],
                        return_exceptions=True
                    )
    except (ConnectionResetError, asyncio.CancelledError):
        pass
    finally:
        writer.close()
        print(f"[ws_relay] lldb disconnected")


async def main():
    # Start WebSocket server
    ws_server = await websockets.serve(ws_handler, WS_HOST, WS_PORT)
    print(f"[ws_relay] WebSocket server on ws://{WS_HOST}:{WS_PORT}")

    # Start TCP server
    tcp_server = await asyncio.start_server(tcp_handler, TCP_HOST, TCP_PORT)
    print(f"[ws_relay] TCP server on {TCP_HOST}:{TCP_PORT}")
    print(f"[ws_relay] Ready. Waiting for lldb + browser connections...")

    # Handle graceful shutdown
    loop = asyncio.get_event_loop()
    stop = loop.create_future()

    def handle_signal():
        if not stop.done():
            stop.set_result(None)

    for sig in (signal.SIGINT, signal.SIGTERM):
        loop.add_signal_handler(sig, handle_signal)

    await stop
    print("\n[ws_relay] Shutting down...")
    ws_server.close()
    tcp_server.close()


if __name__ == "__main__":
    asyncio.run(main())
