"""lldb Python script for LiveViz debug bridge.

Runs inside lldb's embedded Python (stdlib only, NO pip packages).
Extracts Executor state on breakpoint hit and sends via TCP to ws_relay.py.

Usage in lldb:
  (lldb) command script import scripts/debug_bridge.py
  (lldb) liveviz-connect
  (lldb) b Executor::next_command
  (lldb) r
  # On breakpoint hit, state is automatically sent to LiveViz

Architecture:
  This script (lldb Python) → TCP socket → ws_relay.py → WebSocket → LiveViz browser
"""

import json
import socket
import struct

# Global TCP connection
_tcp_sock = None
_auto_send = True
_tick_counter = 0


def _connect(host="127.0.0.1", port=8005):
    """Connect TCP socket to ws_relay.py."""
    global _tcp_sock
    try:
        _tcp_sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        _tcp_sock.connect((host, port))
        print(f"[liveviz] Connected to relay at {host}:{port}")
        return True
    except ConnectionRefusedError:
        print(f"[liveviz] ERROR: Cannot connect to {host}:{port}. Start ws_relay.py first.")
        _tcp_sock = None
        return False


def _send_json(data):
    """Send JSON data over TCP (ndjson: one line per message)."""
    global _tcp_sock
    if _tcp_sock is None:
        return False
    try:
        msg = json.dumps(data, separators=(",", ":")) + "\n"
        _tcp_sock.sendall(msg.encode("utf-8"))
        return True
    except (BrokenPipeError, ConnectionResetError, OSError) as e:
        print(f"[liveviz] Send failed: {e}")
        _tcp_sock = None
        return False


def _extract_state(frame, thread):
    """Extract Executor state from lldb frame using SBValue API.

    Executor::next_command(int exec_time_limit, vector<ExecutionCommand>& agent_command)
    - this->env->system_states  (vector<State>)
    - this->env->goal_locations (vector<vector<pair<int,int>>>)
    - this->env->rows, this->env->cols
    - agent_command parameter   (vector<ExecutionCommand>)
    """
    global _tick_counter

    result = {"_td": 1, "t": _tick_counter, "r": 0, "c": 0, "a": [], "_src": "lldb"}
    _tick_counter += 1

    try:
        # Access this->env
        this_val = frame.FindVariable("this")
        if not this_val.IsValid():
            print("[liveviz] WARNING: 'this' not found in frame")
            return result

        env_ptr = this_val.GetChildMemberWithName("env")
        if not env_ptr.IsValid():
            print("[liveviz] WARNING: 'this->env' not found")
            return result

        env_val = env_ptr.Dereference()

        # Map dimensions
        rows = env_val.GetChildMemberWithName("rows").GetValueAsSigned()
        cols = env_val.GetChildMemberWithName("cols").GetValueAsSigned()
        result["r"] = rows
        result["c"] = cols

        # system_states: vector<State>
        states = env_val.GetChildMemberWithName("system_states")
        num_agents = states.GetNumChildren()

        # agent_command: vector<ExecutionCommand> (function parameter)
        cmd_var = frame.FindVariable("agent_command")

        # goal_locations: vector<vector<pair<int,int>>>
        goals = env_val.GetChildMemberWithName("goal_locations")

        agents = []
        for i in range(num_agents):
            state = states.GetChildAtIndex(i)
            loc = state.GetChildMemberWithName("location").GetValueAsSigned()
            ori = state.GetChildMemberWithName("orientation").GetValueAsSigned()

            counter_val = state.GetChildMemberWithName("counter")
            ctr = counter_val.GetChildMemberWithName("count").GetValueAsSigned() if counter_val.IsValid() else 0

            delay_val = state.GetChildMemberWithName("delay")
            delay_in = 0
            if delay_val.IsValid():
                d = delay_val.GetChildMemberWithName("inDelay")
                delay_in = 1 if (d.IsValid() and d.GetValueAsUnsigned() != 0) else 0

            # Command (GO=0, STOP=1 in enum, but we output GO=1, STOP=0 for LiveViz)
            cmd = 0  # default STOP
            if cmd_var.IsValid() and i < cmd_var.GetNumChildren():
                cmd_child = cmd_var.GetChildAtIndex(i)
                cmd_enum = cmd_child.GetValueAsUnsigned()
                cmd = 1 if cmd_enum == 0 else 0  # GO=0 in enum → 1 in output

            # Goal
            goal = -1
            if goals.IsValid() and i < goals.GetNumChildren():
                agent_goals = goals.GetChildAtIndex(i)
                if agent_goals.IsValid() and agent_goals.GetNumChildren() > 0:
                    first_goal = agent_goals.GetChildAtIndex(0)
                    if first_goal.IsValid():
                        goal_first = first_goal.GetChildMemberWithName("first")
                        if goal_first.IsValid():
                            goal = goal_first.GetValueAsSigned()

            row = loc // cols if cols > 0 and loc >= 0 else -1
            col = loc % cols if cols > 0 and loc >= 0 else -1
            agents.append([row, col, ori, cmd, ctr, delay_in, goal])

        result["a"] = agents

    except Exception as e:
        print(f"[liveviz] Extract error: {e}")

    return result


def _breakpoint_callback(frame, bp_loc, extra_args, internal_dict):
    """Called when breakpoint hits at end of Executor::next_command()."""
    if not _auto_send or _tcp_sock is None:
        return False  # Don't stop

    thread = frame.GetThread()
    state = _extract_state(frame, thread)
    sent = _send_json(state)

    if sent:
        n = len(state.get("a", []))
        print(f"[liveviz] Tick {state['t']}: {n} agents → LiveViz")

    return False  # Don't stop execution (continue automatically)


# ============ lldb commands ============

def liveviz_connect(debugger, command, result, internal_dict):
    """Connect to ws_relay.py TCP server."""
    parts = command.strip().split()
    host = parts[0] if len(parts) > 0 and parts[0] else "127.0.0.1"
    port = int(parts[1]) if len(parts) > 1 else 8005
    _connect(host, port)


def liveviz_break(debugger, command, result, internal_dict):
    """Set breakpoint at Executor::next_command exit with auto-send callback."""
    tick = int(command.strip()) if command.strip() else -1
    target = debugger.GetSelectedTarget()

    # Set breakpoint at the closing brace of next_command
    bp = target.BreakpointCreateByName("Executor::next_command")
    if bp.IsValid():
        bp.SetScriptCallbackFunction("debug_bridge._breakpoint_callback")
        if tick >= 0:
            bp.SetCondition(f"m_ticks == {tick}")
            print(f"[liveviz] Breakpoint set at Executor::next_command (tick={tick})")
        else:
            print(f"[liveviz] Breakpoint set at Executor::next_command (every tick)")
    else:
        print("[liveviz] ERROR: Failed to set breakpoint")


def liveviz_send(debugger, command, result, internal_dict):
    """Manually send current frame state to LiveViz."""
    target = debugger.GetSelectedTarget()
    process = target.GetProcess()
    thread = process.GetSelectedThread()
    frame = thread.GetSelectedFrame()
    state = _extract_state(frame, thread)
    sent = _send_json(state)
    n = len(state.get("a", []))
    print(f"[liveviz] {'Sent' if sent else 'FAILED'}: tick {state['t']}, {n} agents")


def liveviz_auto(debugger, command, result, internal_dict):
    """Toggle auto-send on breakpoint hit."""
    global _auto_send
    if command.strip().lower() in ("on", "true", "1"):
        _auto_send = True
    elif command.strip().lower() in ("off", "false", "0"):
        _auto_send = False
    else:
        _auto_send = not _auto_send
    print(f"[liveviz] Auto-send: {'ON' if _auto_send else 'OFF'}")


def liveviz_status(debugger, command, result, internal_dict):
    """Show LiveViz bridge status."""
    connected = _tcp_sock is not None
    print(f"[liveviz] TCP: {'connected' if connected else 'disconnected'}")
    print(f"[liveviz] Auto-send: {'ON' if _auto_send else 'OFF'}")
    print(f"[liveviz] Ticks sent: {_tick_counter}")


def __lldb_init_module(debugger, internal_dict):
    """Register lldb commands when script is imported."""
    debugger.HandleCommand("command script add -f debug_bridge.liveviz_connect liveviz-connect")
    debugger.HandleCommand("command script add -f debug_bridge.liveviz_break liveviz-break")
    debugger.HandleCommand("command script add -f debug_bridge.liveviz_send liveviz-send")
    debugger.HandleCommand("command script add -f debug_bridge.liveviz_auto liveviz-auto")
    debugger.HandleCommand("command script add -f debug_bridge.liveviz_status liveviz-status")
    print("[liveviz] Debug bridge loaded. Commands: liveviz-connect, liveviz-break, liveviz-send, liveviz-auto, liveviz-status")
