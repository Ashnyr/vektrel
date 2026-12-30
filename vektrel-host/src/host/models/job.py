import tui
import aiofiles
from host.style import *
from host.gcode import *
from host.messages import *
from host.mcu.instructions import Instruction, Segment, AwaitConfirmation, ToolUp, ToolDown, Home, EndPath
from collections import deque

LOW_WATERMARK = 32
MAX_BUFFER = 150

class JobModel:
    def __init__(self):
        self.queue: deque[tuple[int | None, Instruction]] = deque(maxlen=MAX_BUFFER)
        self.planner_capacity = 0
        self.credits = 0
        
        self.init_job()
        
    def init_job(self):
        self.file_handle = None
        
        self.current_read_line = 0
        self.awaiting_confirmation = False
        self.awaiting_barrier = False
        self.awaiting_tool_action = False
        self.planner_busy = False
        self.refilling = False
        self.finished = False
        self.eof = False
        
        self._confirmation_announced = False
        self._pending_confirmation_line = None
        
    @tui.command
    async def open_file(self, path):
        return FileOpenedMsg(await aiofiles.open(path, mode='r'))
        
    @tui.command
    async def close_file(self):
        if self.file_handle:
            await self.file_handle.close_file()
            self.file_handle = None
        
    @tui.command
    async def convert_geometry(self, path: str):
        try:
            out_path, cached = await gcode_from(f'./input/{path}')
            return GeometryConvertedMsg(Path(out_path), cached)
        
        except Exception as e:
            return ErrorMsg(str(e))
        
    @tui.command
    async def process_geometry(self):
        try:
            while len(self.queue) < MAX_BUFFER:
                if not self.file_handle:
                    raise RuntimeError('File not open')
                
                line = await self.file_handle.readline()
                if not line:
                    return QueueReadyMsg(True)
                
                self.current_read_line += 1
                
                gcode_line = parser.tokenize_line(line)
                for instruction in parser.lowering_pass(gcode_line):
                    self.queue.append([self.current_read_line, instruction])
                
            else:
                return QueueReadyMsg()
            
        except Exception as e:
            return ErrorMsg(str(e))
        
    @tui.command
    def send_instruction(self, instruction):
        return SendMcuMotionCommandMsg(instruction)
    
    def drain_queue(self, cmds: tui.Cmds):
        while self.queue:
            if self.awaiting_confirmation:
                break

            line, instruction = self.queue[0]

            # AwaitConfirmation stops the host until the user confirms.
            if isinstance(instruction, AwaitConfirmation):
                self.awaiting_confirmation = True
                self._pending_confirmation_line = line
                cmds.perform(self.send_instruction(EndPath()))
                self.queue.popleft()
                break

            # Only one barrier may be pending at a time.
            if instruction.is_barrier():
                if self.awaiting_barrier:
                    break

                cmds.perform(self.send_instruction(instruction))

                self.awaiting_barrier = True
                self.awaiting_tool_action = isinstance(
                    instruction,
                    (ToolUp, ToolDown),
                )

                self.queue.popleft()

                if line is not None:
                    cmds.perform(lambda: JobInLineMsg(line))

                # Tool actions may overlap with following segments.
                if self.awaiting_tool_action:
                    continue

                break

            # Non-segment instructions still obey planner ordering.
            if not isinstance(instruction, Segment) and self.planner_busy:
                break

            # A segment needs a planner slot.
            if instruction.consume_credits() and self.credits <= 0:
                break

            cmds.perform(self.send_instruction(instruction))

            if line is not None:
                cmds.perform(lambda: JobInLineMsg(line))

            if instruction.consume_credits():
                self.credits -= 1
                cmds.perform(lambda: CreditsChangedMsg(self.credits))

            if isinstance(instruction, Segment):
                self.planner_busy = True

            self.queue.popleft()

        if len(self.queue) < LOW_WATERMARK and not self.finished and not self.refilling and not self.eof and self.file_handle is not None:
            self.refilling = True
            cmds.perform(self.process_geometry())
            
        

        if (
            self.awaiting_confirmation
            and not self.planner_busy
            and not self._confirmation_announced
        ):
            self._confirmation_announced = True
            line = self._pending_confirmation_line

            if line is None:
                cmds.perform(lambda: InfoMsg(f'Awaiting user confirmation... {s_info("[^y]")}'))
            else:
                cmds.perform(lambda: InfoMsg(
                    f'Awaiting user confirmation... (line {line}) {s_info("[^y]")}'
                ))

            cmds.perform(lambda: AwaitingConfirmationMsg())

        is_empty = len(self.queue) == 0

        if self.eof and is_empty and not self.end_path_sent:
            self.end_path_sent = True
            cmds.perform(self.send_instruction(EndPath()))

        recovered_credits = self.credits == self.planner_capacity

        if (
            self.eof
            and is_empty
            and recovered_credits
            and not self.awaiting_barrier
        ):
            cmds.perform(lambda: JobFinishedMsg())

    def update(self, msg):
        if not accepts_scope(msg, 'job'):
            return

        cmds = tui.Cmds()

        match msg:
            case SyncDataMsg():
                self.init_job()
                self.credits = msg.buffer_slots
                self.planner_capacity = msg.buffer_slots
                self.end_path_sent = False

            case LoadGeometryMsg(path):
                cmds.perform(self.convert_geometry(path))
                if needs_conversion(path):
                    cmds.perform(lambda: ConvertingGeometry())
                cmds.perform(lambda: InfoMsg(f'Loading input/{path}'))

            case GeometryConvertedMsg(out_path):
                cmds.perform(self.open_file(out_path))
                cmds.perform(lambda: InfoMsg(f'Geometry converted. Output: {out_path}'))

            case FileOpenedMsg(file):
                self.file_handle = file
                cmds.perform(self.process_geometry())

            case QueueReadyMsg(eof):
                self.refilling = False
                self.eof = eof
                cmds.perform(lambda: InfoMsg('Queue ready'))
                self.drain_queue(cmds)

            case SegmentCompletedMsg():
                self.credits += 1
                cmds.perform(lambda: CreditsChangedMsg(self.credits))
                cmds.perform(lambda: InfoMsg('Segment finished'))
                self.drain_queue(cmds)

            # case BarrierAckMsg():
            case HomeFinishedMsg() | ToolActionAckMsg() | DwellAckMsg():
                self.awaiting_barrier = False
                self.drain_queue(cmds)

            case ConfirmedMsg():
                self.awaiting_confirmation = False
                self._confirmation_announced = False
                self._pending_confirmation_line = None
                self.drain_queue(cmds)

            case PlannerEmptyMsg():
                self.planner_busy = False
                self.drain_queue(cmds)
                pass

            case SendGCodeMsg(line):
                gcode_line = parser.tokenize_line(line)
                for instruction in parser.lowering_pass(gcode_line):
                    self.queue.append((None, instruction))
                self.drain_queue(cmds)

            case tui.KeyPressMsg('ctrl+y') if self.awaiting_confirmation and self._confirmation_announced:
                cmds.perform(lambda: InfoMsg('proceeding'))
                cmds.perform(lambda: ConfirmedMsg())

            # Cleanup
            case tui.QuitMsg():
                cmds.perform(self.close_file())

        return tui.batch(*cmds)