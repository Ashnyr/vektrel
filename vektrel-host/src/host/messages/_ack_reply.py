from .scope import scoped
from dataclasses import dataclass

@scoped('tab_control')
class EmergencyStopAckMsg: pass

@scoped('tab_control')
class ReleaseStopAckMsg: pass



@scoped('tab_control')
class IncrementalProgAckMsg: pass

@scoped('tab_control')
class AbsoluteProgAckMsg: pass

@scoped('tab_control')
class HomeStartedMsg: pass

@scoped('job')
class DwellAckMsg: pass



@scoped('job', 'tab_control')
@dataclass(frozen=True)
class ToolActionAckMsg:
    state: str

@scoped('tab_control')
@dataclass(frozen=True)
class FeedrateChangedAckMsg:
    value: float
    
@scoped('tab_control')
@dataclass(frozen=True)
class TargetEnqueuedAckMsg:
    value: tuple[float, float]