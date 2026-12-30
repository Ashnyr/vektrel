import tui
import shlex
from tui.colors import *
from tui.elements import *
from tui.widgets.text_input import *
from host.style import *
from host.widgets import *
from host.messages import *
from host.argparser import *
from host.mcu.instructions import *

class TerminalModel:
    def __init__(self):
        self.text_input = TextInputModel()
        self.history = []
        self.history_ptr = -1
        self.text_input_parser = build_input_parser()
        self.log_view = LogViewModel(100, False)
        
        self.text_input.suggestions = [
            'open COM7 115200', # ! HARDCODED
            'close',
            'load',
            'stop',
            'relstop',
            'start',
            'diag get all', # ! HARDCODED
        ]
        
        self.last_input_saved = ''
        self.quit_request = False
        self.quit_focused = True
        
        self.geometry_center = None
        
    def history_append(self, line: str):
        self.history.append(line)
        self.history_ptr = -1
        
    def get_histoty_prev(self):
        if self.history_ptr <= 0:
            self.history_ptr = len(self.history) - 1
        else: 
            self.history_ptr -= 1
            
        return self.history[self.history_ptr]
        
    def get_history_next(self):
        if self.history_ptr >= len(self.history) - 1:
            self.history_ptr = 0
        else: 
            self.history_ptr += 1
            
        return self.history[self.history_ptr]
    
    def focus(self, cmds: tui.Cmds):
        self.text_input.set_value(self.last_input_saved)
        cmds.perform(self.text_input.focus())
        cmds.perform(lambda: TerminalFocusedMsg())
    
    def blur(self, cmds: tui.Cmds):
        self.history_ptr = -1
        self.last_input_saved = self.text_input.value
        self.text_input.set_value('')
        cmds.perform(self.text_input.blur())
    
    def handle_diagnostics(self, args, cmds):
        diag_cmd = {
            "get": "diag",
            "reset": "diag_reset",
        }.get(args.diag_command)

        if diag_cmd is None:
            cmds.perform(lambda: ErrorMsg("Invalid argument for diag"))
            return

        all_kinds = DIAG_CMD.all

        if args.kind == "all":
            kinds = all_kinds
        elif args.kind in all_kinds:
            kinds = [args.kind]
        else:
            cmds.perform(lambda: ErrorMsg("Unknown kind for diag"))
            return

        for kind in kinds:
            cmds.perform(lambda kind=kind: SendMcuDiagCommandMsg(DIAG_CMD.index(kind)))

    def update(self, msg):
        if not accepts_scope(msg, 'terminal') and not accepts_scope(msg, 'log_view'):
            return
        
        cmds = tui.Cmds()
        
        match msg:
            case tui.StartMsg():
                cmds.perform(self.text_input.focus())
            
            case tui.KeyPressMsg(key = 'enter') if self.text_input.value != '' and self.text_input.focused and not self.quit_request:
                line = self.text_input.value.strip()
                
                try:
                    args = self.text_input_parser.parse_args(shlex.split(line))
                except SystemExit:
                    args = argparse.Namespace(command=None)
                                
                sent_to_mcu = False
                                
                match args.command:
                    case 'open':
                        cmds.perform(lambda: OpenSerialMsg(args.port, args.baudrate))
                    case 'close':
                        cmds.perform(lambda: CloseSerialMsg())
                    case 'load':
                        cmds.perform(lambda: LoadGeometryMsg(args.path))
                        
                    case 'stop':
                        cmds.perform(lambda: SendMcuCommandMsg(
                            MCU_CMD.index('stop'), 
                            AckBehavior(EmergencyStopAckMsg())
                        ))
                        sent_to_mcu = True
                    case 'relstop':
                        cmds.perform(lambda: SendMcuCommandMsg(
                            MCU_CMD.index('release_stop'),
                            AckBehavior(ReleaseStopAckMsg())
                        ))
                        sent_to_mcu = True
                    case 'start':
                        cmds.perform(lambda: SendMcuCommandMsg(MCU_CMD.index('start')))
                        sent_to_mcu = True
                        
                    case 'diag':
                        self.handle_diagnostics(args, cmds)
                        
                    # TODO: This is a temporary workaround. Direct MCU commands bypass the job
                    #   queue and can desynchronize the machine position from the job's programmed
                    #   state if used during an intermediate M0 pause. Manual motion should only
                    #   be allowed when the job is safely paused, with position reconciliation
                    #   handled before execution resumes.
                    case 'align-c':
                        geometry_center = ((self.min_x + self.max_x) / 2, (self.min_y + self.max_y) / 2)
                        
                        cmds.perform(lambda: LogMsg(geometry_center))
                        cmds.sequence(
                            lambda: SendMcuMotionCommandMsg(Segment(*geometry_center)),
                            lambda: SendMcuMotionCommandMsg(EndPath())
                        )
                    case 'align-tl':
                        tl = (self.min_x, self.min_y)
                        
                        cmds.perform(lambda: LogMsg(tl))
                        cmds.sequence(
                            lambda: SendMcuMotionCommandMsg(Segment(*tl)),
                            lambda: SendMcuMotionCommandMsg(EndPath())
                        )
                    case 'align-tr':
                        tr = (self.max_x, self.min_y)
                        
                        cmds.perform(lambda: LogMsg(tr))
                        cmds.sequence(
                            lambda: SendMcuMotionCommandMsg(Segment(*tr)),
                            lambda: SendMcuMotionCommandMsg(EndPath())
                        )
                    case 'align-bl':
                        bl = (self.min_x, self.max_y)
                        
                        cmds.perform(lambda: LogMsg(bl))
                        cmds.sequence(
                            lambda: SendMcuMotionCommandMsg(Segment(*bl)),
                            lambda: SendMcuMotionCommandMsg(EndPath())
                        )
                    case 'align-br':
                        br = (self.max_x, self.max_y)
                        
                        cmds.perform(lambda: LogMsg(br))
                        cmds.sequence(
                            lambda: SendMcuMotionCommandMsg(Segment(*br)),
                            lambda: SendMcuMotionCommandMsg(EndPath())
                        )
                        
                    case _:
                        cmds.perform(lambda: SendGCodeMsg(line))
                        sent_to_mcu = True
                        
                if sent_to_mcu:
                    cmds.perform(lambda: LogMsg(f'[ {green("▲")} ] {line}'))
                else:
                    cmds.perform(lambda: LogMsg(f'[ {s_gray(">")} ] {line}'))
                        
                if line in self.history:
                    self.history.remove(line)
                    
                self.history_append(line)
                self.text_input.set_value('')
                
            case GeometryBoundingBoxMsg(min_x, min_y, max_x, max_y):
                self.min_x = min_x
                self.min_y = min_y
                self.max_x = max_x
                self.max_y = max_y
            
            case QuitRequestMsg():
                self.blur(cmds)
                self.quit_request = True
                self.quit_focused = True
            
            case tui.KeyPressMsg(key='up') if len(self.history) > 0 and self.text_input.focused():
                line = self.get_history_next()
                self.text_input.set_value(line)
                
            case tui.KeyPressMsg(key='down') if len(self.history) > 0 and self.text_input.focused():
                line = self.get_histoty_prev()
                self.text_input.set_value(line)
                
            case tui.KeyPressMsg(key='left'):
                self.quit_focused = True
                
            case tui.KeyPressMsg(key='right'):
                self.quit_focused = False
                
            case tui.KeyPressMsg(key='enter') if self.quit_request:
                if self.quit_focused:
                    return tui.quit()
                
                self.focus(cmds)
                self.quit_request = False
                
            case tui.KeyPressMsg(key='ctrl+t'):
                self.text_input.set_value(self.last_input_saved)
                cmds.perform(self.text_input.focus())
                cmds.perform(lambda: TerminalFocusedMsg())
                
            case FocusTerminalMsg():
                self.focus(cmds)
            
            case BlurTerminalMsg():
                self.blur(cmds)
                
            case tui.QuitMsg():
                self.log_view.close()
            
        cmds.perform(self.text_input.update(msg))
        cmds.perform(self.log_view.update(msg))
            
        return tui.batch(*cmds)
    
    def view(self):
        yield Text(s_sep('─'*102))
        yield Space()
        
        yield LogView(self.log_view)
        yield Space()
                
        yield Text(s_sep('─'*102))
        
        if self.quit_request:
            if self.quit_focused:
                yes = f'{s_gray("[")} {(s_info_bold("Yes"))} {s_gray("]")}'
                no = s_gray('No  ')
            else:
                yes = s_gray('  Yes')
                no = f'{s_gray("[")} {s_main_bold("No")} {s_gray("]")}'
            yield Text(f'{yes}  {no} >  Are you sure do you want to exit the program?')
        else:
            yield TextInput(self.text_input) \
                .prompt(s_gray('>')) \
                .prompt_focused(s_main('>'))
            
            if not self.text_input.focused():
                yield Text(s_sep('(Ctrl+T) to type')).y(51).x(85).height(0)
            
        yield Text(s_sep('─'*102))
        yield Text(s_sep_italic('^c: quit • [Alt]←/→: tabs • pgup/pgdn: scroll logs'))