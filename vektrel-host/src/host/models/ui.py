import tui
import time
from host.style import *
from host.messages import *
from tui.colors import *
from tui.elements import *
from .tab_control import ControlTab
from .tab_settings import SettingsTab
from .tab_pipeline import PipelineTab

TITLE_WIDTH = 102

def ease_in_out(t):
    t = max(0.0, min(1.0, t))
    return t * t * t * (t * (t * 6 - 15) + 10)

def progress_bar(current_blocks, width, f, l, r):
    half_width = width // 2
    full_blocks = current_blocks // 2
    has_half = current_blocks % 2 == 1

    right = (f * full_blocks + (l if has_half else '')).ljust(half_width)
    left = right[::-1].translate(str.maketrans(l+r, r+l))

    return left + right

class UiModel:
    def __init__(self):
        self.control_tab = ControlTab()
        self.pipeline_tab = PipelineTab()
        self.settings_tab = SettingsTab()
        
        self.tab_index = 0
        
        self.start_time = time.time() + 0.25
        self.current_blocks = 0
        
    def update(self, msg):
        cmds = tui.Cmds()
        
        match msg:
            case tui.StartMsg():
                cmds.perform(tui.tick(0.2, lambda: TitleAnimationTickMsg()))
                
            case TitleAnimationTickMsg():
                ANIMATION_TIME_SECONDS = 1.1
                t = (time.time() - self.start_time) / ANIMATION_TIME_SECONDS

                self.current_blocks = int(ease_in_out(t) * (TITLE_WIDTH))

                if self.current_blocks < TITLE_WIDTH:
                    cmds.perform(tui.tick(0.02, lambda: TitleAnimationTickMsg()))
            
            case tui.KeyPressMsg('ctrl+left'):
                self.tab_index = (self.tab_index - 1) % 3
                cmds.perform(lambda: TabFocusedMsg(self.tab_index))
                
            case tui.KeyPressMsg('ctrl+right'):
                self.tab_index = (self.tab_index + 1) % 3
                cmds.perform(lambda: TabFocusedMsg(self.tab_index))
            
        cmds.perform(self.control_tab.update(msg))
        cmds.perform(self.pipeline_tab.update(msg))
            
        return tui.batch(*cmds)
    
    def view(self):
        yield Space()
        
        if self.current_blocks == TITLE_WIDTH:
            yield Text(sbg_main_bold('      V E K T R E L         ///         CNC MOTION CONTROLLER         ///         V0.1.0'.ljust(TITLE_WIDTH)))
        else:
            yield Text(s_main(progress_bar(self.current_blocks, TITLE_WIDTH, '█', '▌', '▐')))
        
        t1 = s_main(s_main_bold("CONTROL".center(31))) if self.tab_index == 0 else "CONTROL".center(31)
        t2 = s_main(s_main_bold("PIPELINE".center(32))) if self.tab_index == 1 else "PIPELINE".center(32)
        t3 = s_main(s_main_bold("SETTINGS".center(31))) if self.tab_index == 2 else "SETTINGS".center(31)
        yield Text(s_main('╔════════════════════════════════════════════════════════════════════════════════════════════════════╗'))
        yield Text(f'{s_main("║")}{t1}{gray(">>>")}{t2}{gray(">>>")}{t3}{s_main("║")}')
        
        t1 = ' ○ ' if self.tab_index == 0 else '═══'
        t2 = ' ○ ' if self.tab_index == 1 else '═══'
        t3 = ' ○ ' if self.tab_index == 2 else '═══'
        yield Text(s_main(f'╚══════════════{t1}═══════════════════════════════{t2}════════════════════════════════{t3}══════════════╝'))
        
        match self.tab_index:
            case 0:
                yield from self.control_tab.view()
            case 1:
                yield from self.pipeline_tab.view()
            case 2:
                yield from self.settings_tab.view()