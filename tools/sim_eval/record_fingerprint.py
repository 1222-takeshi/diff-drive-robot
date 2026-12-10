#!/usr/bin/env python3
"""Create or compare an observation-only fingerprint of a record directory."""

import argparse
import hashlib
import json
import os
import re
import stat
import sys
from pathlib import Path

HEADER = {"kind": "record_fingerprint", "version": 1, "algorithm": "sha256"}
NOTE = "Observation only. Empty directories are not detected."
DIRECTORY = os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW
READ = os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK
CHUNK_SIZE = 1024 * 1024


def open_directory(path):
    """Open an absolute path without following links in any component."""
    fd = os.open(path.anchor, DIRECTORY)
    for part in path.parts[1:]:
        try:
            child = os.open(part, DIRECTORY, dir_fd=fd)
        finally:
            os.close(fd)
        fd = child
    return fd


def file_state(info):
    return info.st_dev, info.st_ino, info.st_mode, info.st_size, info.st_mtime_ns, info.st_ctime_ns


def hash_file(directory, name, path, before):
    with os.fdopen(os.open(name, READ, dir_fd=directory), "rb") as stream:
        if file_state(os.fstat(stream.fileno())) != file_state(before):
            raise ValueError(f"file changed before hashing: {path!r}")
        digest = hashlib.sha256()
        for chunk in iter(lambda: stream.read(CHUNK_SIZE), b""):
            digest.update(chunk)
        after = os.stat(name, dir_fd=directory, follow_symlinks=False)
        if file_state(os.fstat(stream.fileno())) != file_state(before) or file_state(after) != file_state(before):
            raise ValueError(f"file changed while hashing: {path!r}")
    return {"path": path, "type": "file", "size": before.st_size, "sha256": digest.hexdigest()}


def scan(directory, prefix=""):
    for name in os.listdir(directory):
        path = prefix + name
        info = os.stat(name, dir_fd=directory, follow_symlinks=False)
        if stat.S_ISDIR(info.st_mode):
            child = os.open(name, DIRECTORY, dir_fd=directory)
            try:
                yield from scan(child, path + "/")
            finally:
                os.close(child)
        elif stat.S_ISLNK(info.st_mode):
            yield {"path": path, "type": "symlink", "target": os.readlink(name, dir_fd=directory)}
        elif stat.S_ISREG(info.st_mode):
            yield hash_file(directory, name, path, info)
        else:
            raise ValueError(f"unsupported record entry: {path!r}")


def read_fingerprint(path):
    with os.fdopen(os.open(path, READ), "rb") as stream:
        if not stat.S_ISREG(os.fstat(stream.fileno()).st_mode):
            raise ValueError("fingerprint must be a regular file")
        data = json.load(stream)
    if (not isinstance(data, dict) or type(data.get("version")) is not int
            or any(data.get(key) != value for key, value in HEADER.items())
            or not isinstance(data.get("entries"), list)):
        raise ValueError("invalid fingerprint header or entries")
    entries = {}
    for entry in data["entries"]:
        if not isinstance(entry, dict):
            raise ValueError("invalid fingerprint entry")
        name = entry.get("path")
        if (not isinstance(name, str) or "\0" in name
                or any(part in ("", ".", "..") for part in name.split("/")) or name in entries):
            raise ValueError(f"invalid or duplicate fingerprint path: {name!r}")
        kind = entry.get("type")
        if kind == "file":
            size, digest = entry.get("size"), entry.get("sha256")
            valid = (entry.keys() == {"path", "type", "size", "sha256"}
                     and type(size) is int and size >= 0
                     and isinstance(digest, str) and re.fullmatch(r"[0-9a-f]{64}", digest))
        elif kind == "symlink":
            target = entry.get("target")
            valid = (entry.keys() == {"path", "type", "target"}
                     and isinstance(target, str) and target and "\0" not in target)
        else:
            valid = False
        if not valid:
            raise ValueError(f"invalid fingerprint entry for {name!r}")
        entries[name] = entry
    return entries


def compare(previous, current):
    return {
        "added": sorted(current.keys() - previous.keys()),
        "removed": sorted(previous.keys() - current.keys()),
        "changed": [
            {"path": path, "fingerprint": previous[path], "current": current[path]}
            for path in sorted(previous.keys() & current.keys()) if previous[path] != current[path]
        ],
    }


def check_output_ancestry(parent_fd, record_fd):
    """Check actual directory identities in case paths moved during the scan."""
    record = os.fstat(record_fd)
    fd = os.dup(parent_fd)
    try:
        while True:
            here = os.fstat(fd)
            if os.path.samestat(here, record):
                raise ValueError("output must be outside the record directory")
            ancestor = os.open("..", DIRECTORY, dir_fd=fd)
            os.close(fd)
            fd = ancestor
            if os.path.samestat(here, os.fstat(fd)):
                return
    finally:
        os.close(fd)


def write_fingerprint(parent, name, record_fd, entries):
    payload = json.dumps({**HEADER, "note": NOTE, "entries": entries}, indent=2) + "\n"
    parent_fd = open_directory(parent)
    try:
        check_output_ancestry(parent_fd, record_fd)
        fd = os.open(name, os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW,
                     0o666, dir_fd=parent_fd)
        with os.fdopen(fd, "w", encoding="utf-8") as stream:
            stream.write(payload)
    finally:
        os.close(parent_fd)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    create_parser = commands.add_parser("create")
    create_parser.add_argument("record", type=Path)
    create_parser.add_argument("--out", required=True, type=Path)
    compare_parser = commands.add_parser("compare")
    compare_parser.add_argument("record", type=Path)
    compare_parser.add_argument("fingerprint", type=Path)
    args = parser.parse_args(argv)

    try:
        root = args.record.parent.resolve(strict=True) / args.record.name
        if root.name == "..":
            root = root.parent.parent
        directory = open_directory(root)
        try:
            if args.command == "create":
                parent = args.out.parent.resolve(strict=True)
                if (parent / args.out.name).is_relative_to(root):
                    raise ValueError("output must be outside the record directory")
            else:
                previous = read_fingerprint(args.fingerprint)
            entries = sorted(scan(directory), key=lambda entry: entry["path"])
            if args.command == "create":
                write_fingerprint(parent, args.out.name, directory, entries)
                return 0
        finally:
            os.close(directory)

        result = compare(previous, {entry["path"]: entry for entry in entries})
        print(json.dumps(result, indent=2))
        return int(any(result.values()))
    except (OSError, ValueError, RuntimeError) as error:
        print(f"record_fingerprint: {error}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
