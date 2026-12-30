from collections import deque
from tui.element import Element
from tui.buffer import TermBuffer
from itertools import islice
from .model import LogViewModel

class LogViewElement(Element):
    def __init__(
        self,
        rect,
        model: LogViewModel,
        view_size: int,
    ):
        super().__init__(rect)
        self.model = model
        self.view_size = view_size
        
        self.model._view_size = view_size
        
    def draw(self, buffer: TermBuffer):
        length = len(self.model._logs)
        start = max(0, length - self.view_size - self.model._scroll_up)
        view = list(islice(self.model._logs, start, length - self.model._scroll_up))
        
        for (index, log) in enumerate(view):
            buffer.move_to(self.x, self.y + index)
            buffer.write(log)