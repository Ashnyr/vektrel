import tui
import serial
import queue
import asyncio
import threading
import emblize_py as emblize
from host.messages import *
from dataclasses import dataclass

class SerialThreadEvent:
    @dataclass(frozen=True)
    class Received:
        packet: Any
        
    @dataclass(frozen=True)
    class Disconnected:
        error: str

def serial_thread(serial: serial.Serial, tx_queue: queue.Queue, rx_queue: queue.Queue):
    decoder = emblize.StreamDecoder(1024, b'\xAA\x55')

    while True:
        try:
            try:
                data = tx_queue.get_nowait()
                serial.write(data)
            except queue.Empty:
                pass

            data = serial.read(serial.in_waiting or 1)
            if data:
                for msg in decoder.push(data):
                    rx_queue.put_nowait(SerialThreadEvent.Received(msg))

        except Exception as e:
            err = repr(e)
            rx_queue.put_nowait(SerialThreadEvent.Disconnected(err))
            break  
        
class SerialModel:
    def __init__(self):
        self.serial = None
        self.tx_queue = queue.Queue()
        self.rx_queue = queue.Queue()
    
    def init_model(self, port: str, baudrate: int):
        try:
            self.serial = serial.Serial(port, baudrate, 
                timeout=0.01,
                write_timeout=1.0,
                rtscts=False,
                dsrdtr=False
            )
            self.serial.set_buffer_size(rx_size=65536, tx_size=65536)
            threading.Thread(
                target=serial_thread,
                args=(self.serial, self.tx_queue, self.rx_queue),
                daemon=True
            ).start()
            
            return tui.batch(lambda: SerialOpenedMsg(port, baudrate), self.poll_queue())
        
        except Exception as e:
            err = str(e)
            return lambda: ErrorMsg(err)
     
    @tui.command   
    def close(self):
        if self.serial:
            self.serial.close()
            
        self.__init__()
        return SerialDisconnectedMsg()
            
    @tui.command
    def write(self, data):
        if not self.serial:
            return ErrorMsg('Attempting to use a port that has not been initialized')
        self.tx_queue.put_nowait(data)
            
    @tui.command
    async def poll_queue(self):
        while True:
            try:
                event = self.rx_queue.get_nowait()
            except queue.Empty:
                await asyncio.sleep(0.001)
                continue

            match event:
                case SerialThreadEvent.Received(msg):
                    return McuMessageReceived(msg)
                case SerialThreadEvent.Disconnected(error):
                    return SerialDisconnectedMsg(error)
    
    def update(self, msg):
        if not accepts_scope(msg, 'serial'):
            return        
        
        cmds = tui.Cmds()
        
        match msg:
            case OpenSerialMsg(port, baudrate):
                cmds.perform(self.init_model(port, baudrate))
                
            case SerialDisconnectedMsg(err):
                cmds.perform(lambda: ErrorMsg(f'Device disconnected. [{err}]'))
            
            case WriteSerialMsg(data):
                cmds.perform(self.write(data))
            
            case McuMessageReceived():
                cmds.perform(self.poll_queue())
                
            case CloseSerialMsg():
                cmds.perform(self.close())
                
            case tui.QuitMsg():
                cmds.perform(self.close())
            
        return tui.batch(*cmds)
