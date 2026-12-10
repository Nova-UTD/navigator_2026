"""Reject direct ROS imports/includes in Navigator's core source trees."""

import argparse
import ast
from pathlib import Path
import re


CPP_SUFFIXES = {".c", ".cc", ".cpp", ".cxx", ".h", ".hh", ".hpp", ".hxx", ".ipp", ".tpp"}
CPP_INCLUDE = re.compile(r'^\s*#\s*include\s*[<"]([^>"]+)[>"]', re.MULTILINE)
CPP_COMMENT = re.compile(r"//[^\n]*|/\*.*?\*/", re.DOTALL)


def is_ros_package(name):
    return name in {"rclpy", "rclcpp"} or name.endswith("_msgs")


def python_violations(source, path):
    for node in ast.walk(ast.parse(source, filename=str(path))):
        if isinstance(node, ast.Import):
            modules = (item.name for item in node.names)
        elif isinstance(node, ast.ImportFrom) and node.level == 0:
            modules = (node.module or "",)
        else:
            continue
        for module in modules:
            if is_ros_package(module.split(".", 1)[0]):
                yield node.lineno, module


def cpp_violations(source):
    # Preserve line numbers and ignore instructions shown inside comments.
    code = CPP_COMMENT.sub(lambda m: " " * 2 + "\n" * m[0].count("\n"), source)
    for match in CPP_INCLUDE.finditer(code):
        header = match[1]
        if is_ros_package(header.split("/", 1)[0]):
            yield code.count("\n", 0, match.start(1)) + 1, header


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    root = parser.parse_args().source
    if not root.is_dir():
        parser.error(f"{root} is not a source directory")

    failures = 0
    for path in sorted(root.rglob("*")):
        if "core" not in path.relative_to(root).parts[:-1] or not path.is_file():
            continue
        if path.suffix == ".py":
            violations = python_violations(path.read_text(encoding="utf-8"), path)
        elif path.suffix in CPP_SUFFIXES:
            violations = cpp_violations(path.read_text(encoding="utf-8"))
        else:
            continue
        for line, dependency in violations:
            print(f"{path}:{line}: {dependency} belongs in the ROS wrapper, not core")
            failures += 1
    return int(failures > 0)


if __name__ == "__main__":
    raise SystemExit(main())
