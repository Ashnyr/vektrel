import tui
from host import *
from host.messages import *
from host.ack import AckBehavior, next_cid
from host.mcu.instructions import MCU_CMD, Home

DIAG_MCU_CMD_INDEX = MCU_CMD.index('diag')

class SenderModel:
    @tui.command
    def send_frame(self, obj):
        try:
            b = emblize.encode(obj)
            
            frame = bytearray()
            frame.extend(b'\xAA\x55')
            frame.extend(len(b).to_bytes(2, byteorder='big'))
            frame.extend(b)
            
            return WriteSerialMsg(frame)
            
        except Exception as e:
            return FatalMsg(str(e))
    
    def update(self, msg):
        if not accepts_scope(msg, 'sender'):
            return
        
        cmds = tui.Cmds()
        
        match msg:
            case SendMcuMotionCommandMsg(cmd):
                cid, obj = cmd.serializable()
                cmds.perform(self.send_frame(obj))
                cmds.perform(lambda: PendingAckMsg(cid, cmd.on_ack()))
                
                if isinstance(cmd, Home):
                    cmds.perform(lambda: HomeStartedMsg())
            
            case SendMcuCommandMsg(index, ack_msg):
                if ack_msg is None:
                    ack_msg = AckBehavior.none()
                
                cid = next_cid()
                obj = {
                    'id': emblize.U16(cid),
                    'kind': emblize.Enum(index, None)
                }
                cmds.perform(self.send_frame(obj))
                
                if ack_msg.required:
                    cmds.perform(lambda: PendingAckMsg(cid, ack_msg))
                
            # best-effort: we do not invalidate the link or block if this Ack is lost
            # it is for diagnostic purposes only and does not participate in the acknowledgment protocol
            case SendMcuDiagCommandMsg(index):
                cid = next_cid()
                obj = {
                    'id': emblize.U16(cid),
                    'kind': emblize.Enum(DIAG_MCU_CMD_INDEX, emblize.Enum(index, None))
                }
                cmds.perform(self.send_frame(obj))
                
        return tui.batch(*cmds)