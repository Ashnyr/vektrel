from typing import Literal

Scope = Literal['serial', 'link', 'receiver', 'sender', 'job', 'terminal', 'controls', 'log_view', 'tab_control', 'tab_pipeline', 'tab_settings']

def scoped(*scopes: Scope):
    def decorator(cls):
        cls.scopes = frozenset(scopes)
        return cls
    
    return decorator

def accepts_scope(msg, scope: Scope):
    msg_scopes = getattr(type(msg), "scopes", None)

    if msg_scopes is None:
        return True  # global

    return scope in msg_scopes