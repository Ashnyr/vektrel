import tui
import time
from math import sqrt
from tui.colors import *
from tui.elements import *
from tui.widgets.spinner import *
from host.style import *
from host.messages import *
from host.gcode import parser
from host.mcu.instructions import *
from typing import Literal

def format_time(total: float) -> str:
    h = int(total // 3600)
    m = int((total % 3600) // 60)
    s = int(total % 60)
    
    return f"{h:02d}:{m:02d}:{s:02d}"

def truncate_start(text, max_len):
    if max_len <= 3:
        return "." * max_len
    return text if len(text) <= max_len else "..." + text[-(max_len - 3):]

MachineState = Literal['idle', 'homing', 'runnig', 'waiting', 'emergency stop']
MachineMode = Literal['ABSOLUTE', 'INCREMENTAL']
ToolState = Literal['up', 'down']
ProgramState = Literal['idle']
PlannerState = Literal['idle', 'streaming', 'draining']

class ControlTab:
    def __init__(self):
        self.is_online = False
        
        self.start_time = time.time()
        self.start_runtime = None
        
        self.state: MachineState = 'idle'
        self.mode: MachineMode = 'ABSOLUTE'
        self.feedrate = 0
        self.accel = 0
        self.uptime = 0
        
        self.pos = (0, 0)
        self.target = (0, 0)
        self.dgt = (0, 0)
        self.travel = 0
        
        self.homed = False
        self.x_limit = False
        self.y_limit = False
        self.x_limit_spinner_m = SpinnerModel()
        self.y_limit_spinner_m = SpinnerModel()
        self.x_limit_spinner_m.frames = SPINNERS['dot']
        self.x_limit_spinner_m.frame = 2 # add a small animation offset
        self.y_limit_spinner_m.frames = SPINNERS['dot']
        self.boundary = (0, 0, 0, 0) # listed in clock wise direction
        
        # ? UNIMPLEMENTED
        self.tool_state: ToolState = 'up'
        self.tool_id = 1
        self.tool_angle = 0
        self.tool_diameter = 0.50
        self.tool_xoffset = 0.0
        self.tool_yoffset = 0.0
        
        self.gcode_file = None
        self.gcode_line = 0
        self.total_gcode_lines = 0
        self.runtime = 0
        self.est_time = 0
        self.source = None
        self.source_info = ''
        
        self.planner_capacity = 0
        self.taken_slots = 0
        self.planner_state: PlannerState = 'idle'
        
        self.port = ''
        self.baudrate = 0
        self.ack_count = 0
 
    def gen_progress_bar(self, t: float, width: int) -> tuple[str, str]:
        bar = ''
        bar_right = ''
        progress_reached = False
        
        for i in range(width):
            if i / width < t:
                bar += '━'
            else:
                if progress_reached:
                    bar_right += '━'
                else:
                    bar_right += '╺'
                progress_reached = True
                
        return (bar, bar_right)
    
    @tui.command
    async def run_estimator(self, path):
        width = self.boundary[1] - self.boundary[3]
        height = self.boundary[0] - self.boundary[2]
        try:
            est = await parser.estimate(path, width, height, self.feedrate)
        except FileNotFoundError:
            return ErrorMsg('Estimator binary could not be found. [/vektrel-motion]\n$ cargo build --release --bin estimator --features bin')
        except Exception as e:
            return ErrorMsg(f'Failed to run estimator binary: {e}')
        self.total_gcode_lines = est.lines
        self.est_time = est.duration_seconds
        
        return GeometryBoundingBoxMsg(est.min_x, est.min_y, est.max_x, est.max_y)
    
    @tui.command
    def set_state(self, state: MachineState):
        if self.state == state:
            return

        was_active = self.state in ('running', 'homing')
        will_be_active = state in ('running', 'homing')

        self.state = state

        if not was_active and will_be_active:
            return SendMcuCommandMsg(MCU_CMD.index('enable_position_reports'))

        elif was_active and not will_be_active:
            return SendMcuCommandMsg(MCU_CMD.index('disable_position_reports'))
    
    def update(self, msg):
        if not accepts_scope(msg, 'tab_control'):
            return        
        
        cmds = tui.Cmds()
        
        match msg:
            case tui.StartMsg():
                self.uptime = time.time() - self.start_time
                cmds.perform(lambda: tui.TickMsg())
                
            # --- Tick ---
                
            case tui.TickMsg():
                self.uptime = time.time() - self.start_time
                if self.start_runtime is not None:
                    self.runtime = time.time() - self.start_runtime
                cmds.perform(tui.every(0.5, lambda: tui.TickMsg()))
                
            # --- Conection ---
            
            case SerialOpenedMsg(port, baudrate):
                self.is_online = True
                self.port = port
                self.baudrate = baudrate
                
            case SerialDisconnectedMsg():
                self.is_online = False
            
            # --- Machine config sync ---
            
            case SyncDataMsg():
                self.planner_capacity = msg.buffer_slots
                self.feedrate = msg.feedrate
                self.accel = msg.acceleration
                self.boundary = msg.boundary
                
            # --- State ---
                
            case EmergencyStopAckMsg():
                cmds.perform(self.set_state('emergency stop'))
                
            case ReleaseStopAckMsg():
                cmds.perform(self.set_state('idle'))
                
            case AwaitingConfirmationMsg():
                cmds.perform(self.set_state('waiting'))
                
            case AbsoluteProgAckMsg():
                self.mode = 'ABSOLUTE'

            case IncrementalProgAckMsg():
                self.mode = 'INCREMENTAL'
                
            case FeedrateChangedAckMsg(value):
                self.feedrate = value
                
            case PlannerEmptyMsg():
                cmds.perform(self.set_state('idle')) # ? 
                
            case ConvertingGeometry():
                self.source_info = '(converting...)'
                
            # --- Position ---
                
            case TargetEnqueuedAckMsg(value):
                cmds.perform(self.set_state('running'))
                self.x_limit = False
                self.x_limit = False
                self.target = value
                
            case PositionReportMsg(value):
                self.pos = value
                if self.mode == 'ABSOLUTE':
                    self.dgt = (value[0] - self.pos[0], value[1] - self.pos[1])
                else:
                    self.dgt = value
                
            case SegmentCompletedMsg():
                self.travel += sqrt(self.dgt[0]*self.dgt[0] + self.dgt[1]*self.dgt[1])
                
            # --- Homing ---
                
            case HomeStartedMsg():
                cmds.perform(self.set_state('homing'))
                self.homing = True
                self.x_limit = False
                self.y_limit = False
                cmds.perform(self.x_limit_spinner_m.start())
                cmds.perform(self.y_limit_spinner_m.start())
                
            case XLimitReachedMsg():
                self.x_limit = True
                cmds.perform(self.x_limit_spinner_m.stop())
                
            case YLimitReachedMsg():
                self.y_limit = True
                cmds.perform(self.y_limit_spinner_m.stop())
                
            case HomeFinishedMsg():
                cmds.perform(self.set_state('idle'))
                self.x_limit = True
                self.y_limit = True
                self.homed = True
                
                cmds.perform(self.x_limit_spinner_m.stop())
                cmds.perform(self.y_limit_spinner_m.stop())
                
            # --- Tool ---
                
            case ToolActionAckMsg(state):
                self.tool_angle = 10 if state == 'up' else 45
                self.tool_state = state
                
            # --- Planner ---
            
            case CreditsChangedMsg(value):
                self.taken_slots = self.planner_capacity - value
                    
            case StreamingMsg():
                self.planner_state = 'streaming'
                
            case DrainingMsg():
                self.planner_state = 'draining'
                
            case PlannerEmptyMsg():
                self.planner_state = 'idle'
                
            # --- Job ---
            
            case LoadGeometryMsg(path):
                self.source = Path(path).suffix[1:].upper()

            case GeometryConvertedMsg(path, cached):
                self.gcode_file = path.name
                self.start_runtime = time.time()
                self.runtime = 0
                cmds.perform(self.run_estimator(path))
                
                if cached:
                    self.source_info = '(cached)'
                else:
                    self.source_info = ''
                
            case JobInLineMsg(line):
                self.gcode_line = line
                
            case JobFinishedMsg():
                self.start_runtime = None
                self.planner_state = 'draining'
                
            # --- Statistics
                
            case AckMsg():
                self.ack_count += 1
                
        cmds.perform(self.x_limit_spinner_m.update(msg))
        cmds.perform(self.y_limit_spinner_m.update(msg))
                
        return tui.batch(*cmds)
    
    # Wasn't that hard
    def view(self):
        yield Text(s_sep('─'*102))
        if self.is_online:
            status = s_info('▸  ONLINE')
        else: 
            status = s_main('▸  OFFLINE')
        if self.state == 'emergency stop':
            yield Text(f'  {s_h3("SYSTEM")}  {status}  {s_sep("│")}  {s_main(f"⚠  {self.state.upper()}")}')
        else:
            yield Text(f'  {s_h3("SYSTEM")}  {status}  {s_sep("│")}  {s_info(f"♦ {self.state.upper()}")}')
        yield Text(s_sep('─'*102))
            
        ljust = 27
        mjust = 35
        rjust = 32
        yield S1_T
        
        yield S1_L1

        yield S1_L2
        
        if self.state == 'idle':
            left = f'STATE    :  {s_gray(self.state.upper())}'.ljust(ljust + 15)
        elif self.state == 'emergency stop':
            left = f'STATE    :  {s_main(self.state.upper())}'.ljust(ljust + 20)
        else:
            left = f'STATE    :  {s_info(self.state.upper())}'.ljust(ljust + 22)
        if self.x_limit_spinner_m.running:
            right = 'X MIN'.ljust(rjust)
        elif self.x_limit:
            right = f'X MIN      {GREEN_OK}'.ljust(rjust + 22)
        else:
            right = 'X MIN      ○'.ljust(rjust)
        yield Text(f'{VL} {left}{VL} {S1_L3_MIDDLE}{VL} {right} {VL}')
        
        left = f'MODE     :  {self.mode}'.ljust(ljust)
        if self.y_limit_spinner_m.running:
            right = 'Y MIN'.ljust(rjust)
        elif self.y_limit:
            right = f'Y MIN      {GREEN_OK}'.ljust(rjust + 22)
        else:
            right = 'Y MIN      ○'.ljust(rjust)
        yield Text(f'{VL} {left}{VL} {S1_SEPARATOR} {VL} {right} {VL}')
        
        left = f'FEEDRATE :  {self.feedrate} mm/min'.ljust(ljust)
        if self.homed and self.mode == 'ABSOLUTE':
            middle = f' X     {self.pos[0]:+09.3f} mm   {self.dgt[0]:+09.3f} mm'.ljust(mjust)
        else:
            middle = f' X   {s_blue("Δ")} {self.pos[0]:+09.3f} mm   {self.dgt[0]:+09.3f} mm'.ljust(mjust + 22)
        yield Text(f'{VL} {left}{VL} {middle}{VL} {S1_RIGHT_SPACE} {VL}')
        
        left = f'ACCEL    :  {self.accel} mm/s²'.ljust(ljust)
        if self.homed and self.mode == 'ABSOLUTE':
            middle = f' Y     {self.pos[1]:+09.3f} mm   {self.dgt[1]:+09.3f} mm'.ljust(mjust)
        else:
            middle = f' Y   {s_blue("Δ")} {self.pos[1]:+09.3f} mm   {self.dgt[1]:+09.3f} mm'.ljust(mjust + 22)
        right = f'BOUNDARY :  {s_gray("+----WORK AREA ----+")}'.ljust(rjust + 16)
        yield Text(f'{VL} {left}{VL} {middle}{VL} {right}{VL}')
        
        if self.homed:
            left = f'HOME     :  {GREEN_OK}'.ljust(ljust + 22)
        else:
            left = f'HOME     :  {s_warn("REQUIRED!")}'.ljust(ljust + 22)
        right = f'-x   {self.boundary[3]:>5}  {s_gray("|                  |")}'.ljust(rjust + 16)
        yield Text(f'{VL} {left}{VL} {S1_MIDDLE_SPACE}{VL} {right}{VL}')
        
        left = f'UPTIME   :  {format_time(self.uptime)}'.ljust(ljust)
        width = self.boundary[1] - self.boundary[3]
        height = self.boundary[0] - self.boundary[2]
        right = f'+x   {self.boundary[1]:>5}  {s_gray(f"| {width:>5} x {height:<5} mm |")}'.ljust(rjust + 16)
        yield Text(f'{VL} {left}{VL} {S1_MIDDLE_SPACE}{VL} {right}{VL}')
        
        right = f'-y   {self.boundary[2]:>5}  {s_gray("|                  |")}'.ljust(rjust + 16)
        yield Text(f'{VL} {S1_LEFT_SPACE}{VL} {S1_SEPARATOR} {VL} {right}{VL}')
        
        middle = f'TRAVEL :  {self.travel:07.2f} mm'.ljust(mjust)
        right = f'+y   { self.boundary[1]:>5}  {s_gray("+------------------+")}'.ljust(rjust + 16)
        yield Text(f'{VL} {S1_LEFT_SPACE}{VL} {middle}{VL} {right}{VL}')
        
        yield S1_B

        # --- SECTION 2 ---
        
        ljust = 28
        rjust = 66
        yield S2_T
        
        yield S2_L1
        
        yield S2_L2
        
        if self.tool_state == 'up':
            left = f'              {s_cyan("┊")}'.ljust(ljust + 14)
        else:
            left = ''.ljust(ljust)
        if self.gcode_file is None:
            file = '(none)'
        else:
            file = truncate_start(self.gcode_file, 20)
        right = f'FILE      :  {file}'.ljust(rjust)
        yield Text(f'{VL} {left}{VL} {VL} {right} {VL}')
        
        if self.tool_state == 'up':
            left = f'           │\ {s_cyan("┊")} /│'.ljust(ljust + 14)
        else:
            left = f'              {s_cyan("┊")}'.ljust(ljust + 14)
        right = f'LINE      :  {self.gcode_line} / {self.total_gcode_lines}'.ljust(rjust)
        yield Text(f'{VL} {left}{VL} {VL} {right} {VL}')
        
        if self.tool_state == 'up':
            left = f'           │  {s_cyan("┊")}  │'.ljust(ljust + 14)
        else:
            left = f'           │\ {s_cyan("┊")} /│'.ljust(ljust + 14)
        if self.total_gcode_lines == 0:
            pr, pl = s_gray('╺'+"━"*13), ''
            percent = '0'
        else:
            t = self.gcode_line / self.total_gcode_lines
            pl, pr = self.gen_progress_bar(t, 14)
            percent = str(round(t * 100))
        right = f'PROGRESS  :  {s_info(pl)}{s_gray(pr)} {f"({percent}%)".ljust(38)}'.ljust(rjust)
        yield Text(f'{VL} {left}{VL} {VL} {right} {VL}')
        
        if self.tool_state == 'up':
            left = f'            \ {s_cyan("┊")} /'.ljust(ljust + 14)
        else:
            left = f'           │  {s_cyan("┊")}  │'.ljust(ljust + 14)
        right = f'RUN TIME  :  {format_time(self.runtime)}'.ljust(rjust)
        yield Text(f'{VL} {left}{VL} {VL} {right} {VL}')
        
        if self.tool_state == 'up':
            left = f'             \{s_cyan("┊")}/'.ljust(ljust + 14)
        else:
            left = f'            \ {s_cyan("┊")} /'.ljust(ljust + 14)
        right = f'EST. TIME :  {format_time(self.est_time)}'.ljust(rjust)
        yield Text(f'{VL} {left}{VL} {VL} {right} {VL}')
        
        if self.tool_state == 'up':
            left = f'              {s_main("↓")}'.ljust(ljust + 20)
        else:
            left = f'             \{s_cyan("┊")}/'.ljust(ljust + 14)
        if self.source is None:
            right = f'SOURCE    :  -'.ljust(rjust)
        else:
            right = f'SOURCE    :  {s_info(self.source)} {self.source_info}'.ljust(rjust + 22)
        yield Text(f'{VL} {left}{VL} {VL} {right} {VL}')
        
        if self.tool_state == 'down':
            left = s_main("↓")
        else:
            left = " "
        yield Text(f'{VL}               {left}             {VL}{s_sep(" └────────────────────────────────────────────────────────────────────┘")}')
        
        # --- SECTION 3 ---
        
        ljust = 28
        mjust = 41
        rjust = 23
        if self.tool_state == 'down':
            left = s_main("¯")
        else:
            left = "¯"
        yield Text(f'{VL}            ¯¯¯{left}¯¯¯          {VL}{s_sep(" ┌──────────────────────────────────────────┬─────────────────────────┐")}')
        
        left = f'ID       :  {self.tool_id:03}'.ljust(ljust)
        yield Text(f'{VL} {left}{VL} {VL} {S3_L1_MIDDLE}{VL} {S3_L1_RIGHT} {VL}')
        
        left = f'ANGLE    :  {f"{self.tool_angle}°".ljust(3)}'.ljust(ljust)
        yield Text(f'{VL} {left}{VL} {VL} {S3_MIDDLE_SPACE}{VL} {S3_RIGHT_SPACE} {VL}')
        
        left = f'DIAMETER :  {self.tool_diameter:03.2f} mm'.ljust(ljust)
        if self.planner_capacity == 0:
            pl, pr = s_main("╺"+"━"*23), ''
            percent = '0'
        else:
            t = self.taken_slots / self.planner_capacity
            pl, pr = self.gen_progress_bar(t, 24)
            percent = str(round(t * 100))
        filled = f'{self.taken_slots}{s_sep("/")}{self.planner_capacity}'.center(29)
        middle = f'{s_info(pl)}{s_main(pr)}{filled}{f"({percent}%)".rjust(6)}   '
        if self.is_online:
            right = f'ON {self.port}'.center(rjust)
        else:
            right = s_main('OFFLINE').center(rjust + 20)
        yield Text(f'{VL} {left}{VL} {VL} {middle}{VL} {right} {VL}')
        
        left = f'OFFSET X :  {self.tool_xoffset:03.2f} mm'.ljust(ljust)
        if self.is_online:
            right = f'AT {self.baudrate}'.center(rjust)
        else:
            right = ''.ljust(rjust)
        yield Text(f'{VL} {left}{VL} {VL} {S3_MIDDLE_SPACE}{VL} {right} {VL}')
        
        left = f'OFFSET Y :  {self.tool_yoffset:03.2f} mm'.ljust(ljust)
        if self.planner_state == 'streaming':
            middle = f'STATE :  {s_info("STREAMING...")}'.ljust(mjust + 9)
        elif self.planner_state == 'draining':
            middle = f'STATE :  {s_blue("DRAINING...")}'.ljust(mjust + 22)
        else:
            middle = f'STATE :  {gray("IDLE")}'.ljust(mjust + 9)
        right = f'{self.ack_count} ACKs'.rjust(rjust)
        yield Text(f'{VL} {left}{VL} {VL} {middle}{VL} {right} {VL}')
        
        yield S3_B
        
        if self.x_limit_spinner_m.running:
            yield Spinner(self.x_limit_spinner_m) \
                .color('green') \
                .height(0) \
                .x(78).y(11)
                
        if self.y_limit_spinner_m.running:
            yield Spinner(self.y_limit_spinner_m) \
                .color('green') \
                .height(0) \
                .x(78).y(12)
        
VL = s_sep('│')
GREEN_OK = s_info('OK')
 
# --- SECTION 1 ---

ljust = 27
mjust = 35
rjust = 32
S1_T = Text(s_sep('┌────────────────────────────┬────────────────────────────────────┬──────────────────────────────────┐'))

S1_LEFT_SPACE = ' '*ljust
S1_MIDDLE_SPACE = ' '*mjust
S1_RIGHT_SPACE = ' '*rjust

left = s_h3('STATUS').ljust(ljust + 24)
middle = s_h3('AXIS POSITION (ABS)').ljust(mjust + 24)
right = s_h3('LIMITS').ljust(rjust + 24)

S1_L1 = Text(f'{VL} {left}{VL} {middle}{VL} {right} {VL}')
S1_L2 = Text(f'{VL} {S1_LEFT_SPACE}{VL} {S1_MIDDLE_SPACE}{VL} {S1_RIGHT_SPACE} {VL}')
S1_L3_MIDDLE = 'AXIS      MACHINE         DGT'.ljust(mjust)
S1_SEPARATOR = s_sep('─'*(mjust - 1))
S1_B = Text(s_sep('└────────────────────────────┴────────────────────────────────────┴──────────────────────────────────┘'))

# --- SECTION 2 ---

ljust = 28
rjust = 66
S2_T = Text(s_sep('┌─────────────────────────────┐ ┌────────────────────────────────────────────────────────────────────┐'))

S2_LEFT_SPACE = ' '*ljust
S2_RIGHT_SPACE = ' '*rjust

left = s_h3('TOOL').ljust(ljust + 24)
right = s_h3('PROGRAM').ljust(rjust + 24)

S2_L1 = Text(f'{VL} {left}{VL} {VL} {right} {VL}')
S2_L2 = Text(f'{VL} {S2_LEFT_SPACE}{VL} {VL} {S2_RIGHT_SPACE} {VL}')
S3_B = Text(s_sep('└─────────────────────────────┘ └──────────────────────────────────────────┴─────────────────────────┘'))

# --- SECTION 3 ---

ljust = 28
mjust = 41
rjust = 23

S3_MIDDLE_SPACE = ' '*mjust
S3_RIGHT_SPACE = ' '*rjust

S3_L1_MIDDLE = f'{s_h3("BLOCK BUFFER")}          {s_sep("[0x7A1E:9C28:1F00]")} '
S3_L1_RIGHT = s_h3("LINK").ljust(rjust + 24)