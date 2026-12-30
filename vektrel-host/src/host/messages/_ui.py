from dataclasses import dataclass

class TitleAnimationTickMsg():
    _renders_ui = True
    pass

@dataclass
class TabFocusedMsg:
    index: int
    _renders_ui = True