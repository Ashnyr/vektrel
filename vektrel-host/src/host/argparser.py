import argparse

class SilentArgumentParser(argparse.ArgumentParser):
    def error(self, message):
        pass

    def print_usage(self, file=None):
        pass

    def print_help(self, file=None):
        pass

def build_input_parser():
    parser = SilentArgumentParser(prog='app')
    subparsers = parser.add_subparsers(dest='command')

    for command in ('stop', 'relstop', 'start', 'close', 'align-c', 'align-tl', 'align-tr', 'align-bl', 'align-br'):
        subparsers.add_parser(command)

    # load
    load = subparsers.add_parser('load')
    load.add_argument('path')

    # open
    open_cmd = subparsers.add_parser('open')
    open_cmd.add_argument('port')
    open_cmd.add_argument('baudrate')
    
    # diag
    diag = subparsers.add_parser('diag')
    diag_subparsers = diag.add_subparsers(dest='diag_command')

    diag_run = diag_subparsers.add_parser('get')
    diag_run.add_argument('kind')

    diag_reset = diag_subparsers.add_parser('reset')
    diag_reset.add_argument('kind')

    return parser