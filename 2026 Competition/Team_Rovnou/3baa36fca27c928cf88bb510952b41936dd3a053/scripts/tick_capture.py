#!/usr/bin/env python3
"""Capture tick dump lines from solver stderr, write ndjson + optional WebSocket.

Reads stdin (piped stderr from solver), filters lines with "_td":1,
writes them to output file. All other lines pass through to stderr.

Usage:
  ./build-tickdump/lifelong ... 2>&1 | python3 scripts/tick_capture.py --output ticks.ndjson
  # With WebSocket live streaming:
  ./build-tickdump/lifelong ... 2>&1 | python3 scripts/tick_capture.py --output ticks.ndjson --ws-port 8003
"""

import sys
import json
import argparse
import threading


def main():
    parser = argparse.ArgumentParser(description="Capture tick dump from stderr")
    parser.add_argument("--output", default="ticks.ndjson",
                        help="Output file for tick dump ndjson")
    parser.add_argument("--ws-port", type=int, default=0,
                        help="WebSocket server port (0=disabled)")
    args = parser.parse_args()

    ws_clients = set()
    ws_server_task = None

    # Optional WebSocket server
    if args.ws_port > 0:
        try:
            import asyncio
            import websockets

            async def handler(websocket):
                ws_clients.add(websocket)
                try:
                    async for _ in websocket:
                        pass  # We only send, not receive
                finally:
                    ws_clients.discard(websocket)

            async def serve():
                async with websockets.serve(handler, "localhost", args.ws_port):
                    await asyncio.Future()  # run forever

            def run_ws():
                loop = asyncio.new_event_loop()
                asyncio.set_event_loop(loop)
                loop.run_until_complete(serve())

            ws_thread = threading.Thread(target=run_ws, daemon=True)
            ws_thread.start()
            print(f"[tick_capture] WebSocket server on ws://localhost:{args.ws_port}",
                  file=sys.stderr)
        except ImportError:
            print("[tick_capture] WARNING: websockets not installed, WS disabled",
                  file=sys.stderr)

    tick_count = 0
    pass_count = 0

    with open(args.output, "w") as f:
        for line in sys.stdin:
            stripped = line.rstrip("\n\r")
            if '"_td":1' in stripped:
                f.write(stripped + "\n")
                tick_count += 1
                # Broadcast to WebSocket clients
                if ws_clients:
                    import asyncio
                    for ws in list(ws_clients):
                        try:
                            asyncio.run_coroutine_threadsafe(
                                ws.send(stripped), asyncio.get_event_loop()
                            )
                        except Exception:
                            ws_clients.discard(ws)
            else:
                sys.stderr.write(line)
                pass_count += 1

    print(f"[tick_capture] Done: {tick_count} ticks captured, "
          f"{pass_count} lines passed through", file=sys.stderr)


if __name__ == "__main__":
    main()
