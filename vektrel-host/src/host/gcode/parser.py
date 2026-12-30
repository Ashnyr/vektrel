import re
import asyncio
from pathlib import Path
from host.paths import *
from host.mcu.instructions import *
from dataclasses import dataclass, fields
    
TOKEN_RE = re.compile(r'([A-Z])([-+]?\d*\.?\d+)')
COMMENT_RE = re.compile(r'\(.*?\)|;.*$')

class UnsupportedGCodeError(Exception): pass

@dataclass
class Word:
    letter: str
    value: int | float
    
@dataclass
class Line:
    items: list[Word]
    
def tokenize_line(line: str) -> Line:
    line = COMMENT_RE.sub('', line)
    
    tokens = []
    
    for letter, value_str in TOKEN_RE.findall(line):
        letter = letter.upper()

        if "." in value_str:
            value = float(value_str)
        else:
            value = int(value_str)

        tokens.append(Word(letter, value))

    return Line(tokens)

def lowering_pass(line: Line) -> list[Instruction]:
    out = []
    
    # insertion index
    segment_index = None
    dwell_index = None
    
    xs = None
    ys = None
    ps = None
    feedrate = None
    
    for w in line.items:
        match w.letter, w.value:
            case 'G', 1:
                segment_index = len(out)
            
            case 'G', 90:
                out.append(AbsoluteProgramming())
                
            case 'G', 91:
                out.append(IncrementalProgramming())
                
            case 'G', 28:
                out.append(Home())
                
            case 'G', 4:
                dwell_index = len(out)
                
            case 'M', 0:
                out.append(AwaitConfirmation())
                
            case 'M', 3:
                out.append(ToolDown())
                
            case 'M', 5:
                out.append(ToolUp())
                
            case 'F', value:
                feedrate = value
                
            case 'X', value:
                xs = value
                
            case 'Y', value:
                ys = value
                
            case 'P', value:
                ps = value
                
            case letter, value:
                UnsupportedGCodeError(f'Unsupported code: {letter}{value}')
                
    
    if segment_index is not None:
        out.insert(
            segment_index,
            Segment(
                x=xs,
                y=ys,
            )
        )
        
    if dwell_index is not None:
        out.insert(
            dwell_index,
            Dwell(ps)
        )
        
    # Feedate is always modal. And takes precedence over everything else on 
    # the same line, even if it appears at the end of it.
    if feedrate is not None:
        out.insert(0, Feedrate(value))
        
    return out

@dataclass(frozen=True)
class EstResult:
    lines: int
    duration_seconds: float
    min_x: float
    min_y: float
    max_x: float
    max_y: float

async def estimate(gcode: Path, width: float, height: float, feedrate: float) -> EstResult:
    cmd = [
        ESTIMATOR_BIN,
        '--gcode', str(gcode),
        '--width', str(width),
        '--height', str(height),
        '--base-feedrate', str(feedrate),
        '--ignore-unknown-gcode',
    ]
    
    proc = await asyncio.create_subprocess_exec(
        *cmd,
        stdout=asyncio.subprocess.PIPE,
        stderr=asyncio.subprocess.PIPE
    )
    
    stdout, stderr = await proc.communicate()
    
    if proc.returncode != 0:
        raise Exception(stderr.decode().strip())
    
    values = stdout.decode().strip()
    
    return EstResult(*[
        f.type(v.strip())
            for f, v in zip(fields(EstResult), values.split(","))
    ])