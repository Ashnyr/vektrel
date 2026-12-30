from .scope import scoped
from dataclasses import dataclass

# ----- Responses -----

@scoped('job', 'link', 'receiver', 'tab_control')
@dataclass(frozen=True)
class SyncDataMsg:
    buffer_slots: int
    feedrate: float
    acceleration: float
    boundary: tuple[float, float, float, float]
    
# ----- Events -----

@scoped('tab_control')
@dataclass(frozen=True)
class PositionReportMsg:
    value: tuple[float, float]

@scoped('job', 'receiver', 'tab_control')
class HomeFinishedMsg: pass

@scoped('receiver', 'tab_control')
class XLimitReachedMsg: pass

@scoped('receiver', 'tab_control')
class YLimitReachedMsg: pass

@scoped('job', 'tab_control')
class SegmentCompletedMsg: pass

@scoped('job', 'receiver', 'tab_control')
class PlannerEmptyMsg: pass

# ----- Acknowledgment -----    

@scoped('link', 'tab_control')
@dataclass(frozen=True)
class AckMsg:
    cid: int
    
    
# ----- Diagnostics -----