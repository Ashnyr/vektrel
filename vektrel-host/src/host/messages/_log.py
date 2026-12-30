from .scope import scoped
from dataclasses import dataclass

@scoped('log_view')
@dataclass(frozen=True)
class LogMsg:
    log: str

@scoped('log_view')
@dataclass(frozen=True)
class InfoMsg:
    log: str

@scoped('log_view')    
@dataclass(frozen=True)
class WarnMsg:
    log: str

@scoped('log_view')
@dataclass(frozen=True)
class ErrorMsg:
    log: str

@scoped('log_view')    
@dataclass(frozen=True)
class FatalMsg:
    log: str

@scoped('log_view')    
@dataclass(frozen=True)
class McuInfoMsg:
    log: str

@scoped('log_view')    
@dataclass(frozen=True)
class McuWarnMsg:
    log: str

@scoped('log_view')    
@dataclass(frozen=True)
class McuErrorMsg:
    log: str

@scoped('log_view')    
@dataclass(frozen=True)
class McuPanicMsg:
    f: str