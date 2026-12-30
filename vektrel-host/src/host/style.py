from tui.colors import ANSI_RESET

def s_main(text: str):
    return f'\033[38;2;255;0;96m{text}{ANSI_RESET}'

def s_sep(text: str):
    return f'\033[38;2;78;74;110m{text}{ANSI_RESET}'

def s_sep_italic(text: str):
    return f'\033[3;38;2;78;74;110m{text}{ANSI_RESET}'

def s_gray(text: str):
    return f'\x1b[38;5;240m{text}{ANSI_RESET}'

def s_light_gray(text: str):
    return f'\033[38;2;128;128;128m{text}{ANSI_RESET}'

def s_h3(text: str):
    return f'\033[1;38;2;12;232;223m{text}{ANSI_RESET}'

def s_main_bold(text: str):
    return f'\033[1;38;2;255;0;96m{text}{ANSI_RESET}'

def sbg_main(text: str):
    return f'\033[48;2;255;0;96m{text}{ANSI_RESET}'

def s_cyan(text: str):
    return f'\x1b[38;5;87m{text}{ANSI_RESET}'

def sbg_main_bold(text: str):
    return f"\033[1;38;2;20;24;24;48;2;255;0;96m{text}{ANSI_RESET}"

def s_section(text: str):
    return f'\033[38;2;255;0;60m{text}{ANSI_RESET}'

def s_warn(text: str):
    return f'\033[38;2;255;144;32m{text}{ANSI_RESET}'

def s_blue(text: str):
    return f'\033[38;2;10;142;255m{text}{ANSI_RESET}'

def s_info(text: str):
    return f'\033[38;2;160;255;32m{text}{ANSI_RESET}'

def s_info_bold(text: str):
    return f'\033[1;38;2;160;255;32m{text}{ANSI_RESET}'