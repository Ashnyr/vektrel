from tui.builder import ElementBuilder
from tui.element import Rect
from .element import LogViewElement
from .model import LogViewModel

class LogView(ElementBuilder):
    def __init__(self, model: LogViewModel):
        super().__init__()
        self._model = model
        self._view_size = None
        
    def view_size(self, size: int):
        self._view_size = size
        return self
    
    def build(self):
        height = 10
        width = 30 if self._width is None else self._width
        rect = Rect(self._x, self._y, width, height)
                
        return LogViewElement(
            rect,
            self._model,
            height
        )