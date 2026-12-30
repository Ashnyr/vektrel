import hashlib
import asyncio.subprocess
import json
from host.paths import *
from pathlib import Path
from tomlkit import TOMLDocument, parse

class ConversionError(Exception):
    """Base exception for conversion-related errors."""


class UnsupportedFileExtError(ConversionError):
    """Raised when the input file extension is not supported."""


class VpypeError(ConversionError):
    """Raised when vpype fails to process a file."""


class VpypeNotInstalled(ConversionError):
    """Raised when vpype cannot be found."""

def load_cache() -> set[str]:
    """Load the conversion cache from disk."""

    if not CACHE_FILE.exists():
        return set()

    try:
        with CACHE_FILE.open("r", encoding="utf-8") as file:
            data = json.load(file)
    except (OSError, json.JSONDecodeError) as exc:
        raise ConversionError(
            f"Could not read cache file: {CACHE_FILE}"
        ) from exc

    if not isinstance(data, list):
        raise ConversionError(
            f"Invalid cache format in: {CACHE_FILE}"
        )

    return set(data)

def save_cache(cache: set[str]) -> None:
    """Save the conversion cache to disk."""

    try:
        CACHE_FILE.parent.mkdir(parents=True, exist_ok=True)

        with CACHE_FILE.open("w", encoding="utf-8") as file:
            json.dump(sorted(cache), file, indent=2)
    except OSError as exc:
        raise ConversionError(
            f"Could not save cache file: {CACHE_FILE}"
        ) from exc


def hash_file(path: Path) -> str:
    """Return the SHA-256 hash of a file."""

    try:
        with path.open("rb") as file:
            return hashlib.file_digest(file, "sha256").hexdigest()
    except OSError as exc:
        raise ConversionError(
            f"Could not read file for hashing: {path}"
        ) from exc
    
def load_config() -> TOMLDocument:
    """Load and parse the application configuration."""

    try:
        with CONFIG_FILE.open("r", encoding="utf-8") as file:
            return parse(file.read())
    except OSError as exc:
        raise ConversionError(
            f"Could not read config file: {CONFIG_FILE}"
        ) from exc
    except Exception as exc:
        raise ConversionError(
            f"Invalid TOML configuration: {CONFIG_FILE}"
        ) from exc
    
async def run_vpype(
    input_svg: Path,
    output_gcode: Path,
) -> str | None:
    """Convert an SVG file to G-code using vpype."""

    config = load_config()
    pipeline = config.get("pipeline", {})

    profile = pipeline.get("gwrite-profile")
    if not profile:
        raise ConversionError(
            "Missing 'gwrite-profile' in [pipeline] configuration."
        )
    
    # Many of these settings may will configurable in the future 
    cmd = [
        'vpype',
        'read', input_svg,
        'scale', '1.25', '1.25',
        'translate', '--', '2.5cm', '3cm',
        'linesimplify', '--tolerance', '0.18',
        'linemerge',
        'linesort',
        'gwrite', '--profile', config['gwrite-profile'],
        output_gcode
    ]
    
    vpype_config = pipeline.get("vpype-c-path")

    if vpype_config and vpype_config != "default":
        cmd[1:1] = ["--config", str(vpype_config)]

    try:
        process = await asyncio.create_subprocess_exec(
            *cmd,
            stdout=asyncio.subprocess.PIPE,
            stderr=asyncio.subprocess.PIPE,
        )
    except FileNotFoundError as exc:
        raise VpypeNotInstalled(
            "vpype could not be found. Make sure it is installed "
            "and available in PATH."
        ) from exc
    except OSError as exc:
        raise VpypeError(
            f"Could not start vpype: {exc}"
        ) from exc

    stdout, stderr = await process.communicate()

    stdout_text = stdout.decode(errors="replace")
    stderr_text = stderr.decode(errors="replace")

    if process.returncode != 0:
        message = stderr_text.strip() or stdout_text.strip()

        raise VpypeError(
            f"vpype failed with exit code {process.returncode}"
            + (f": {message}" if message else ".")
        )

    return stdout_text or None

async def gcode_from(input_path: str | Path) -> tuple[str, bool]:
    """
    Return the G-code path for an input file.

    Returns:
        (output_path, from_cache)
    """

    input_path = Path(input_path)

    if not input_path.is_file():
        raise FileNotFoundError(
            f"Input file not found: {input_path}"
        )

    extension = input_path.suffix.lower()

    if extension == ".gcode":
        return str(input_path), False

    if extension != ".svg":
        raise UnsupportedFileExtError(
            f"Unsupported file extension: {extension or '<none>'}"
        )

    output_path = OUTPUT_PATH / f"{input_path.name}.gcode"

    file_hash = hash_file(input_path)

    cache = load_cache()

    if file_hash in cache and output_path.is_file():
        return str(output_path), True

    OUTPUT_PATH.mkdir(parents=True, exist_ok=True)

    await run_vpype(
        input_svg=input_path,
        output_gcode=output_path,
    )

    if not output_path.is_file():
        raise VpypeError(
            f"vpype completed successfully, but the output file "
            f"was not created: {output_path}"
        )

    cache.add(file_hash)
    save_cache(cache)

    return str(output_path), False

def needs_conversion(input_path: str | Path) -> bool:
    """Return whether the file requires conversion to G-code."""

    return Path(input_path).suffix.lower() == ".svg"