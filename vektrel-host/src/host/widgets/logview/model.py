import tui
from tui.colors import *
from tui.utils import raw_str
from host.style import *
from host.paths import *
from host.messages import *
from collections import deque
from datetime import datetime

class LogViewModel:
    def __init__(self, max_logs: int, logs_file=True):
        self._logs_file_enabled = logs_file
        self._scroll_up = 0
        self._view_size = 0
        self._logs = deque(maxlen=max_logs)
        
        if self._logs_file_enabled:
            LOGS.mkdir(exist_ok=True)
            
            timestamp = datetime.now().strftime("%Y-%m-%dT%H-%M-%S")
            self._ans_file = open(LOGS / f'{timestamp}.ans', 'a+', encoding='utf-8')
            self._log_file = open(LOGS / f'{timestamp}.log', 'a+', encoding='utf-8')
        
    def update(self, msg):
        if not accepts_scope(msg, 'log_view'):
            return
        
        cmds = tui.Cmds()
        
        match msg:
            # Host Logs
            case LogMsg(log):
                self.log(log)
            
            case InfoMsg(log):
                self.info(log)
                
            case WarnMsg(log):
                self.warn(log)
            
            case ErrorMsg(log):
                self.error(log)
                
            # MCU Logs
            case McuInfoMsg(log):
                self.mcu_info(log)
                
            case McuWarnMsg(log):
                self.mcu_warn(log)
            
            case McuErrorMsg(log):
                self.mcu_error(log)
                
            case McuPanicMsg(log):
                self.mcu_panic(log)
            
            # Fatal. Exit program
            case FatalMsg(log):
                self.fatal(log)
                cmds.perform(lambda: tui.QuitMsg())
                
            case tui.KeyPressMsg('pageup'):
                if self._scroll_up < len(self._logs) - self._view_size:
                    self._scroll_up += 1
            
            case tui.KeyPressMsg('pagedown'):
                if self._scroll_up > 0:
                    self._scroll_up -= 1
        
        return tui.batch(*cmds)
    
    def _inner_log(self, log: str):
        dtime = datetime.now().strftime("%H:%M:%S")
        self._logs.append(f'{s_light_gray(dtime)} {log}')
        
        if self._logs_file_enabled:
            self._ans_file.write(f'{s_light_gray(dtime)} {log}\n')
            self._log_file.write(f'{dtime} {raw_str(log)}\n')
            self._ans_file.flush()
            self._log_file.flush()
        
    def log(self, log: str):
        self._inner_log(log)
        
    def info(self, log: str):
        self._inner_log(f'[ {s_gray("SYS")} ] {bold(s_info("INFO"))}  {log}')

    def warn(self, log: str):
        self._inner_log(f'[ {s_gray("SYS")} ] {bold(s_warn('WARN'))}  {log}')

    def error(self, log: str):
        self._inner_log(f'[ {s_gray("SYS")} ] {bold(s_main("ERROR"))}  {log}')

    def fatal(self, log: str):
        self._inner_log(f'[ {s_gray("SYS")} ] {bold(s_main("FATAL!"))}  {log}')

    def mcu_info(self, log: str):
        self._inner_log(f'[ {s_gray("MCU")} ] {bold(s_info("INFO"))}  {log}')

    def mcu_warn(self, log: str):
        self._inner_log(f'[ {s_gray("MCU")} ] {bold(s_warn('WARN'))}  {log}')

    def mcu_error(self, log: str):
        self._inner_log(f'[ {s_gray("MCU")} ] {bold(s_main("ERROR"))}  {log}')

    def mcu_panic(self, log):
        self._inner_log(f'[ {s_gray("MCU")} ] {bold(s_main("PANIC!"))}  {log}')

    def close(self):
        if self._logs_file_enabled:
            if not self._ans_file.closed:
                self._ans_file.close()
                
            if not self._log_file.closed:
                self._log_file.close()