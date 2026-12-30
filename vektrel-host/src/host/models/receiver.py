import tui
import emblize_py as emblize
from host.messages import *

class ReceiverModel:
    def __init__(self):
        self.rx_seq = 0
    
    @tui.command
    def handle_response(self, response: emblize.Enum):
        match response.variant_index:
            case 0:
                return SyncDataMsg(
                    response.inner['bs'].inner - 2,
                    response.inner['fr'].inner,
                    response.inner['ac'].inner,
                    response.inner['bo'].inner
                )
    
    @tui.command
    def handle_event(self, event: emblize.Enum):
        match event.variant_index:
            case 0:
                return PositionReportMsg(event.inner.inner)
            case 1:
                return HomeFinishedMsg()
            case 2:
                return XLimitReachedMsg()
            case 3:
                return YLimitReachedMsg()
            case 4:
                return SegmentCompletedMsg()
            case 5:
                return PlannerEmptyMsg()
    
    @tui.command
    def handle_ack(self, cid):
        return AckMsg(cid.inner)
        
    @tui.command
    def handle_log(self, log: emblize.Enum):
        match log.variant_index:
            case 0:
                return McuInfoMsg(log.inner)
            case 1:
                return McuWarnMsg(log.inner)
            case 2:
                return McuErrorMsg(log.inner)
            case 3:
                return McuPanicMsg(log.inner)
            
    @tui.command
    def handle_diagnostic(self, diag: emblize.Enum):
        match diag.variant_index:
            case 0:
                return InfoMsg(f'Total decoded commands: {diag.inner.inner}')
            case 1:
                return InfoMsg(f'Total dropped messages: {diag.inner.inner}')
            case 2:
                return InfoMsg(f'Total underrun count: {diag.inner.inner}')
            case 3:
                if diag.inner['min'].inner == (1 << 32) - 1:
                    return InfoMsg('No data on `Plan target` time stats has been recorded so far')   
                else:
                    return InfoMsg(f'Plan target time stats: min {diag.inner['min']}μs - max {diag.inner['max']}μs - avg {diag.inner['avg']}')
            case 4:
                return InfoMsg(f'Block buffer length: {diag.inner.inner}')
            case i:
                return WarnMsg(f'Unknown diagnostic message received with index {i}')
    
    def update(self, msg):
        if not accepts_scope(msg, 'receiver'):
            return
        
        cmds = tui.Cmds()
        
        match msg:
            case McuMessageReceived(msg):
                match msg.variant_index:
                    case 0:
                        cmds.perform(self.handle_response(msg.inner))
                    case 1:
                        cmds.perform(self.handle_event(msg.inner))
                    case 2:
                        cmds.perform(self.handle_ack(msg.inner))
                    case 3:
                        cmds.perform(self.handle_log(msg.inner))    
                    case 4:
                        cmds.perform(self.handle_diagnostic(msg.inner))
                    case _:
                        cmds.perform(lambda: WarnMsg('Unknown MCU message received'))
                        
            case SyncDataMsg():
                cmds.perform(lambda: InfoMsg(f'Synchronization data received'))
                            
            case XLimitReachedMsg():
                cmds.perform(lambda: InfoMsg('X limit reached'))
                
            case YLimitReachedMsg():
                cmds.perform(lambda: InfoMsg('Y limit reached'))
                        
            case HomeFinishedMsg():
                cmds.perform(lambda: McuInfoMsg('Homing finished'))
            
            case PlannerEmptyMsg():
                cmds.perform(lambda: InfoMsg('Motion planner empty'))
                
                        
        return tui.batch(*cmds)