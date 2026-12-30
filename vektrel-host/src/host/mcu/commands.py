from typing import Literal, get_args

class _CmdTable[T]:
    def __init__(self, allowed: type[T]):
        self.all = get_args(allowed)
        
    def index(self, value: T):
        return self.all.index(value)
    
# IMPORTANT:
# The order of these Literal values is part of the protocol.
# The MCU expects enum IDs, so we use the index in this table as the numeric value.
# Reordering entries changes the transmitted IDs and breaks compatibility.

_McuCmdKind = Literal[
    'handshake',
    'handshake_acknowledgment',
    'stop',
    'release_stop',
    'start',
    'enable_position_reports',
    'disable_position_reports',
    'motion',
    'diag',
    'diag_reset'
]

_MotionCmdKind = Literal[
    'segment',
    'absolute_programming',
    'incremental_programming',
    'feedrate',
    'home',
    'tool_up',
    'tool_down',
    'dwell_millis',
    'end_path'
]

_DiagCmdKind = Literal[
    'decoded_commands',
    'dropped_messages',
    'underrun_count',
    'plan_target',
    'block_buffer_len',
]

MCU_CMD = _CmdTable[_McuCmdKind](_McuCmdKind)
MOTION_CMD = _CmdTable[_MotionCmdKind](_MotionCmdKind)
DIAG_CMD = _CmdTable[_DiagCmdKind](_DiagCmdKind)