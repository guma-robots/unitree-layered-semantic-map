"""Strict fail-closed JSON loader with non-blocking single-FD read, pre-parse depth guard, duplicate-key, and surrogate checks."""

from __future__ import annotations

import json
import math
import os
import stat
from pathlib import Path
from typing import Any, List, Tuple, Union

MAX_JSON_BYTES = 10 * 1024 * 1024  # 10 MiB hard cap
MAX_JSON_DEPTH = 64
MAX_INT_DIGITS = 30


class StrictJSONError(ValueError):
    """Raised when untrusted JSON violates strict safety or parsing constraints."""


def _reject_constant(token: str) -> Any:
    raise StrictJSONError(f"Non-standard JSON constant rejected: {token!r}")


def _parse_int_strict(token: str) -> int:
    digits = token.lstrip("+-")
    if len(digits) > MAX_INT_DIGITS:
        raise StrictJSONError(f"Integer token exceeds {MAX_INT_DIGITS}-digit safety limit")
    return int(token)


def _parse_float_strict(token: str) -> float:
    if len(token) > 64:
        raise StrictJSONError("Float token exceeds 64-character safety limit")
    val = float(token)
    if not math.isfinite(val):
        raise StrictJSONError(f"Non-finite float literal rejected: {token!r}")
    return val


def _no_duplicate_keys(pairs: List[Tuple[str, Any]]) -> dict[str, Any]:
    obj: dict[str, Any] = {}
    for key, value in pairs:
        if key in obj:
            raise StrictJSONError(f"Duplicate JSON object key rejected: {key!r}")
        obj[key] = value
    return obj


def _has_lone_surrogate(text: str) -> bool:
    for ch in text:
        code = ord(ch)
        if 0xD800 <= code <= 0xDFFF:
            return True
    return False


def _prescan_container_depth(raw_text: str, max_depth: int = MAX_JSON_DEPTH) -> None:
    """Reject excessive JSON container nesting before json.loads allocates the object tree."""
    depth = 0
    in_string = False
    escaped = False
    for ch in raw_text:
        if in_string:
            if escaped:
                escaped = False
            elif ch == "\\":
                escaped = True
            elif ch == '"':
                in_string = False
            continue
        if ch == '"':
            in_string = True
        elif ch == "{" or ch == "[":
            depth += 1
            if depth > max_depth:
                raise StrictJSONError(f"JSON nesting depth exceeds safety limit ({max_depth})")
        elif ch == "}" or ch == "]":
            if depth > 0:
                depth -= 1


def _check_containers_and_strings(obj: Any, max_depth: int = MAX_JSON_DEPTH) -> None:
    """Check container nesting depth (independent of leaf type) and reject lone Unicode surrogates in all strings/keys."""
    stack: List[Tuple[Any, int]] = [(obj, 1 if isinstance(obj, (dict, list)) else 0)]
    while stack:
        current, depth = stack.pop()
        if depth > max_depth:
            raise StrictJSONError(f"JSON nesting depth exceeds safety limit ({max_depth})")
        if isinstance(current, str):
            if _has_lone_surrogate(current):
                raise StrictJSONError("Lone Unicode surrogate code point rejected in JSON string")
        elif isinstance(current, dict):
            for key, val in current.items():
                if isinstance(key, str) and _has_lone_surrogate(key):
                    raise StrictJSONError("Lone Unicode surrogate code point rejected in JSON key")
                if isinstance(val, (dict, list)):
                    stack.append((val, depth + 1))
                elif isinstance(val, str) and _has_lone_surrogate(val):
                    raise StrictJSONError("Lone Unicode surrogate code point rejected in JSON string")
        elif isinstance(current, list):
            for item in current:
                if isinstance(item, (dict, list)):
                    stack.append((item, depth + 1))
                elif isinstance(item, str) and _has_lone_surrogate(item):
                    raise StrictJSONError("Lone Unicode surrogate code point rejected in JSON string")


def loads_json_strict(raw_text: str) -> Any:
    """Parse JSON text fail-closed, rejecting duplicate keys, NaN/Inf, lone surrogates, huge ints, and deep nesting."""
    if not isinstance(raw_text, str):
        raise StrictJSONError("JSON input must be a string")
    try:
        raw_bytes = raw_text.encode("utf-8", errors="strict")
    except UnicodeEncodeError as exc:
        raise StrictJSONError(f"Invalid Unicode string (e.g. lone surrogate): {exc}") from exc
    if len(raw_bytes) > MAX_JSON_BYTES:
        raise StrictJSONError(f"JSON payload exceeds {MAX_JSON_BYTES} byte safety limit")
    _prescan_container_depth(raw_text, MAX_JSON_DEPTH)
    try:
        parsed = json.loads(
            raw_text,
            parse_constant=_reject_constant,
            parse_int=_parse_int_strict,
            parse_float=_parse_float_strict,
            object_pairs_hook=_no_duplicate_keys,
        )
    except StrictJSONError:
        raise
    except (json.JSONDecodeError, ValueError, RecursionError) as exc:
        raise StrictJSONError(f"Malformed JSON: {exc}") from exc
    _check_containers_and_strings(parsed, MAX_JSON_DEPTH)
    return parsed


def load_json_file_strict(path: Union[str, Path]) -> Any:
    """Read and strictly parse a UTF-8 JSON file using a non-blocking single open FD with bounded read."""
    p = Path(path)
    flags = os.O_RDONLY | getattr(os, "O_NONBLOCK", 0) | getattr(os, "O_BINARY", 0)
    try:
        fd = os.open(str(p), flags)
    except OSError as exc:
        raise StrictJSONError(f"Cannot open JSON file '{p}': {exc}") from exc

    try:
        with os.fdopen(fd, "rb") as fh:
            st = os.fstat(fh.fileno())
            if not stat.S_ISREG(st.st_mode):
                raise StrictJSONError(f"JSON path is not a regular file: '{p}'")
            if st.st_size > MAX_JSON_BYTES:
                raise StrictJSONError(
                    f"JSON file '{p}' exceeds {MAX_JSON_BYTES} byte safety limit ({st.st_size} bytes)"
                )
            raw_bytes = fh.read(MAX_JSON_BYTES + 1)
    except StrictJSONError:
        raise
    except OSError as exc:
        raise StrictJSONError(f"Cannot read JSON file '{p}': {exc}") from exc

    if len(raw_bytes) > MAX_JSON_BYTES:
        raise StrictJSONError(f"JSON file '{p}' exceeds {MAX_JSON_BYTES} byte safety limit during bounded read")
    try:
        raw_text = raw_bytes.decode("utf-8", errors="strict")
    except UnicodeDecodeError as exc:
        raise StrictJSONError(f"Cannot decode UTF-8 JSON file '{p}': {exc}") from exc
    return loads_json_strict(raw_text)
