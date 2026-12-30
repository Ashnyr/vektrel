from dataclasses import dataclass
from .scope import scoped

@scoped('terminal')
class FocusTerminalMsg: pass

@scoped('terminal')
class BlurTerminalMsg: pass

@scoped('tab_pipeline')
class TerminalFocusedMsg: pass

@scoped('terminal')
@dataclass(frozen=True)
class GeometryBoundingBoxMsg:
    min_x: float
    min_y: float
    max_x: float
    max_y: float