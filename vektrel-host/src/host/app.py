import sys
import tui
from tui import App
from tui.colors import *
from tui.elements import *
from tui.widgets.progress import *
from host.style import *
from host.gcode import *
from host.models import *
from host.messages import *

class Main(App):
    def __init__(self):
        super().__init__()
        self.serial_m = SerialModel()
        self.link_m = LinkModel()
        self.sender_m = SenderModel()
        self.receiver_m = ReceiverModel()
        
        self.job_m = JobModel()
        
        self.terminal_m = TerminalModel()
        self.controls_m = ControlsModel()
        
        self.ui_m = UiModel()
        
        self.error = None
        
    def init_model(self):
        args = sys.argv[1:]
        
        if len(args) < 2:
            return lambda: WarnMsg('No arguments <port> <baudrate> provided')
        
        return self.serial_m.init_model(args[0], args[1])
            
    def update(self, msg):
        cmds = tui.Cmds()
        
        match msg:
            case FatalMsg(log):
                self.error = log
                cmds.perform(lambda: tui.QuitMsg())
                
            case tui.KeyPressMsg(key='ctrl+c'):
                cmds.perform(lambda: QuitRequestMsg())
                
            case ToolActionAckMsg(state):
                cmds.perform(lambda: InfoMsg(f'Tool action performed: {state}'))
                
        cmds.perform(self.serial_m.update(msg))
        cmds.perform(self.link_m.update(msg))
        cmds.perform(self.receiver_m.update(msg))
        cmds.perform(self.sender_m.update(msg))
        
        cmds.perform(self.job_m.update(msg))
        
        cmds.perform(self.terminal_m.update(msg))
        cmds.perform(self.controls_m.update(msg))
        
        cmds.perform(self.ui_m.update(msg))
        
        return tui.batch(*cmds)
    
    def view(self):
        if self.should_close():
            if self.error is not None:
                yield Text(f'[{s_main_bold("FATAL")}] {self.error}')
            return
            
        yield from self.ui_m.view()
        yield from self.terminal_m.view()