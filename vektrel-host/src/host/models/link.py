import tui
from host.ack import *
from host.messages import *
from host.mcu.instructions import *

class LinkModel:
    def __init__(self):
        self.pending: dict[int, AckBehavior] = {}
    
    @tui.command
    def start_shandshake(self):
        return SendMcuCommandMsg(MCU_CMD.index('handshake'))
    
    @tui.command
    def confirm_handshake(self):
        return SendMcuCommandMsg(MCU_CMD.index('handshake_acknowledgment'), AckBehavior.not_required())
    
    @tui.command
    def check_timeout(self, cid):
        if cid in self.pending:
            return ErrorMsg(f'Timeout for id {cid} with reply: {self.pending[cid].reply_msg}')
    
    def update(self, msg):
        if not accepts_scope(msg, 'link'):
            return
        
        cmds = tui.Cmds()
        
        match msg:
            case SerialOpenedMsg():
                cmds.perform(tui.tick(0.5, self.start_shandshake()))
                
            case SyncDataMsg():
                cmds.perform(self.confirm_handshake())
                
            case PendingAckMsg(cid, behavior):
                self.pending[cid] = behavior
                
                if behavior.timeout is not None:
                    timeout_s = behavior.timeout / 1000
                    cmds.perform(tui.tick(timeout_s, self.check_timeout(cid)))
                
            case AckMsg(cid):
                cmds.perform(lambda: self.pending.pop(cid).reply_msg)
                
        return tui.batch(*cmds) 