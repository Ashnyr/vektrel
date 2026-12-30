import emblize_py as emblize
from .scope import scoped
from dataclasses import dataclass
from typing import Any
from host.ack import AckBehavior

@scoped('serial')
@dataclass(frozen=True)
class OpenSerialMsg:
    port: str
    baudrate: int
    
    
@scoped('link', 'tab_control')
@dataclass(frozen=True)    
class SerialOpenedMsg:
    port: str
    baudrate: int

@scoped('serial', 'tab_control')
@dataclass(frozen=True)
class SerialDisconnectedMsg:
    error: Exception

@scoped('serial')
@dataclass(frozen=True)
class WriteSerialMsg:
    data: bytes | bytearray
    

@scoped('receiver', 'serial')
@dataclass(frozen=True)
class McuMessageReceived:
    msg: emblize.Enum
    
    
@scoped('sender')
@dataclass(frozen=True)
class SendMcuCommandMsg:
    variant_idx: int
    behavior: AckBehavior = AckBehavior.none()
    
    
@scoped('sender')
@dataclass(frozen=True)
class SendMcuMotionCommandMsg:
    cmd: Any
    
    
@scoped('sender')
@dataclass(frozen=True)
class SendMcuDiagCommandMsg:
    variant_idx: int
    
    
@scoped('serial')
class CloseSerialMsg(): pass