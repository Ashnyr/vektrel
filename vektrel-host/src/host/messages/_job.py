from .scope import scoped
from typing import Any
from pathlib import Path
from dataclasses import dataclass

@scoped('job', 'tab_control')
@dataclass(frozen=True)
class LoadGeometryMsg:
    path: str
    
@scoped('job', 'tab_control')
class ConvertingGeometry: pass    
    
@scoped('job', 'tab_control')
@dataclass(frozen=True)
class GeometryConvertedMsg:
    out_path: Path
    cached: bool
 
@scoped('job')   
@dataclass(frozen=True)
class QueueReadyMsg:
    eof: bool = False
    

@scoped('job')
@dataclass(frozen=True)
class FileOpenedMsg:
    f: Any
    
    
@scoped('tab_control')
@dataclass(frozen=True)
class JobInLineMsg:
    line: int
    
@scoped('tab_control')
@dataclass(frozen=True)
class CreditsChangedMsg:
    value: int
    
    

@scoped('tab_control')
class AwaitingConfirmationMsg: pass

@scoped('job')
class ConfirmedMsg: pass

@scoped('tab_control')
class DrainingMsg: pass

@scoped('tab_control')
class StreamingMsg: pass

@scoped('tab_control')
class JobFinishedMsg: pass



@scoped('job')
@dataclass(frozen=True)
class SendGCodeMsg:
    line: str
    