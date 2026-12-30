from .scope import scoped
from host.ack import AckBehavior
from dataclasses import  dataclass

@scoped() # ! unused
class LinkLostMsg: pass

@scoped('link')
@dataclass(frozen=True)
class PendingAckMsg:
    cid: int
    behavior: AckBehavior
    