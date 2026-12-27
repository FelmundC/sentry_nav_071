"""Assemble whole ROS node sections without rewriting launch substitutions."""

from pathlib import Path
import sys

import yaml


def compose(directory: Path) -> str:
    sections = ["# 构建生成的 Nav2 参数。请修改 config/params/ 下的源文件并重新编译。"]
    owners = {}
    for path in sorted(directory.rglob("*.yaml")):
        text = path.read_text(encoding="utf-8").rstrip()
        document = yaml.compose(text, Loader=yaml.SafeLoader)
        if not isinstance(document, yaml.MappingNode) or not document.value:
            raise ValueError(f"{path}: expected a mapping of ROS node names")
        for key, _ in document.value:
            if key.value in owners:
                raise ValueError(f"Duplicate node {key.value}: {owners[key.value]} and {path}")
            owners[key.value] = path
        sections.append(f"# {path.relative_to(directory).as_posix()}\n{text}")
    if not owners:
        raise ValueError(f"No parameter files in {directory}")
    return "\n\n".join(sections) + "\n"


if __name__ == "__main__":
    source, output = map(Path, sys.argv[1:])
    output.write_text(compose(source), encoding="utf-8")
