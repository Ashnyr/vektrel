DEFAULT_ACK_TIMEOUT_MS = 5000

class AckBehavior:
    def __init__(
        self,
        reply_msg,
        timeout=DEFAULT_ACK_TIMEOUT_MS,
        required=True,
    ):
        self.required = required
        self.reply_msg = reply_msg
        self.timeout = timeout

    @staticmethod
    def none():
        return AckBehavior(None)

    @staticmethod
    def not_required():
        return AckBehavior(None, required=False)

    @staticmethod
    def pending_forever(reply_msg):
        return AckBehavior(reply_msg, timeout=None)
    
_cmd_id_count = -1

def next_cid() -> int:
    global _cmd_id_count
    
    # 16 bits unsigned int wrap around
    _cmd_id_count = (_cmd_id_count + 1) & 0xFFFF
    return _cmd_id_count