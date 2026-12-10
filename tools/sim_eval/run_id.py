"""Identifier rules shared by session directives and run archives.

A run ID is a single path component with no separators or traversal.
This module lets archive_run and run_session share the grammar without a
circular import.
"""

import re

_RUN_ID_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9._-]*$")


def validate_run_id(raw, error):
    """Return a valid ID or raise the caller's exception type."""
    if not isinstance(raw, str) or not _RUN_ID_RE.fullmatch(raw) \
            or ".." in raw:
        raise error(
            f"run_id: invalid run identifier {raw!r} (letters, digits, "
            "'.', '_' and '-', not starting with a separator)")
    return raw
