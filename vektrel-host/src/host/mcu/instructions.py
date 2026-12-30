import emblize_py as emblize
from dataclasses import dataclass
from host.messages import *
from host.mcu.commands import *
from host.ack import AckBehavior, next_cid

EmblizeSerializable = Any

def make_motion_command(obj: EmblizeSerializable) -> EmblizeSerializable:
    return  {
        'id': emblize.U16(next_cid()),
        'kind': emblize.Enum(MCU_CMD.index('motion'), obj)
    }

class Instruction:
    opcode: int
    id: None | int = None

    def consume_credits(self):
        return False

    def is_barrier(self):
        return False

    def serializable(self):
        motion_cmd = make_motion_command(
            emblize.Enum(self.opcode, self.payload())
        )
        
        self.id = motion_cmd['id'].inner
        
        return (motion_cmd['id'].inner, motion_cmd)

    def payload(self):
        return None
    
    def on_ack(self):
        return AckBehavior.none()

@dataclass
class Segment(Instruction):
    opcode = MOTION_CMD.index('segment')

    x: int | float | None
    y: int | float | None

    def consume_credits(self):
        return True

    def payload(self):
        return {
            "x": None if self.x is None else emblize.Some(emblize.F32(self.x)),
            "y": None if self.y is None else emblize.Some(emblize.F32(self.y)),
        }
        
    def on_ack(self):
        return AckBehavior(TargetEnqueuedAckMsg((self.x, self.y)))

    
class AbsoluteProgramming(Instruction):
    opcode = MOTION_CMD.index('absolute_programming')
    
    def on_ack(self):
        return AckBehavior(AbsoluteProgAckMsg())


class IncrementalProgramming(Instruction):
    opcode = MOTION_CMD.index('incremental_programming')
    
    def on_ack(self):
        return AckBehavior(IncrementalProgAckMsg())
    
@dataclass
class Feedrate(Instruction):
    opcode = MOTION_CMD.index('feedrate')

    value: int | float

    def payload(self):
        return emblize.U32(int(self.value))
    
    def on_ack(self):
        return AckBehavior(FeedrateChangedAckMsg(self.value))
    
class BarrierInstruction(Instruction):
    def is_barrier(self):
        return True
    
class Home(BarrierInstruction):
    opcode = MOTION_CMD.index('home')
    
    def on_ack(self):
        return AckBehavior.none()


class ToolUp(BarrierInstruction):
    opcode = MOTION_CMD.index('tool_up')
    
    def on_ack(self):
        return AckBehavior.pending_forever(ToolActionAckMsg('up'))

class ToolDown(BarrierInstruction):
    opcode = MOTION_CMD.index('tool_down')
    
    def on_ack(self):
        return AckBehavior.pending_forever(ToolActionAckMsg('down'))
    
@dataclass
class Dwell(BarrierInstruction):
    opcode = MOTION_CMD.index('dwell_millis')
    
    millis: int | float
    
    def on_ack(self):
        return AckBehavior(DwellAckMsg(), self.millis + 1000)
    
    def payload(self):
            return emblize.U32(round(self.millis))
        
class EndPath(Instruction):
    opcode = MOTION_CMD.index('end_path')
        
class AwaitConfirmation(Instruction):
    opcode = -1 # It'll never be serialized