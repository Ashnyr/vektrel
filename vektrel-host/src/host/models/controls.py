import tui
from host.messages import *
from host.mcu.instructions import *

class ControlsModel:
    def update(self, msg):
        if not accepts_scope(msg, 'controls'):
            return
        
        cmds = tui.Cmds()
        
        match msg:
            case tui.KeyPressMsg(key='home'):
                cmds.perform(lambda: SendGCodeMsg('G28')) # safe homing
                
            case tui.KeyPressMsg(key='f12'): # ! Oh shit button
                cmds.perform(lambda: SendMcuCommandMsg(
                    MCU_CMD.index('stop'), 
                    AckBehavior(EmergencyStopAckMsg())
                ))
                
            case tui.KeyPressMsg(key='ctrl+r'):
                cmds.perform(lambda: SendMcuCommandMsg(
                    MCU_CMD.index('release_stop'),
                    AckBehavior(ReleaseStopAckMsg())
                ))
        
        return tui.batch(*cmds)