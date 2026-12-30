from pathlib import Path

def _project_root() -> Path:
    path = Path(__file__).resolve()

    while path.parent != path:
        if (path / 'pyproject.toml').exists():
            return path.parent
        path = path.parent

    raise RuntimeError('pyproject.toml not found')

VEKTREL_ROOT = _project_root()

ROOT = VEKTREL_ROOT / 'vektrel-host'
ESTIMATOR_BIN = VEKTREL_ROOT / 'vektrel-motion' / 'target' / 'release' / 'estimator.exe'

LOGS = ROOT / 'logs'
OUTPUT_PATH = ROOT / 'output'
CACHE_FILE = ROOT / 'cache_index.json'
CONFIG_FILE  = ROOT / 'cache_index.json'