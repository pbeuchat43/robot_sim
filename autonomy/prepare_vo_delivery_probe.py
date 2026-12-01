#!/usr/bin/env python3
# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
"""Create a separate ROS component prefix with eye, synchronizer and native callback logs."""
import argparse
import hashlib
import json
from pathlib import Path
import shlex
import shutil
import subprocess


def sha(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream,"sha256").hexdigest()


def prepare(build, prefix, output):
    # Rebuild one translation unit with the workstation installer's own compiler
    # flags, then link the same objects. Keep the selected libraries and resource
    # index read-only. Run this inside the installed prefix's setup.bash.
    build, prefix, output = build.resolve(), prefix.resolve(), output.resolve()
    original = build/"nvidia_wrapper"
    target = build/"wrapper-build/CMakeFiles/visual_slam_node.dir"
    relative = Path("isaac_ros_visual_slam/src/impl/visual_slam_impl.cpp")
    manifest = json.loads((prefix/"manifest.json").read_text())
    if sha(prefix/"install/lib/libvisual_slam_node.so") != manifest["library_sha256"]:
        raise ValueError("selected wrapper differs from its manifest")
    cache = (build/"wrapper-build/CMakeCache.txt").read_text().splitlines()
    compiler = next(x.split("=",1)[1] for x in cache if x.startswith("CMAKE_CXX_COMPILER:"))
    output.mkdir(parents=True,exist_ok=False)
    source = output/"source"/relative
    source.parent.mkdir(parents=True)
    shutil.copyfile(original/relative,source)
    patch = Path(__file__).with_name("vo_delivery_trace.patch")
    subprocess.run(["patch","--batch","--fuzz=0","-p1","-i",patch],cwd=output/"source",check=True)
    flags = (target/"flags.make").read_text().splitlines()
    options = []
    for name in ("CXX_DEFINES","CXX_INCLUDES","CXX_FLAGS"):
        value = next(line.split("=",1)[1] for line in flags if line.startswith(name+" ="))
        options.extend(shlex.split(value))
    obj = output/"trace.o"
    subprocess.run([compiler,*options,"-c",source,"-o",obj],check=True)
    library = output/"lib/libvisual_slam_node.so"
    library.parent.mkdir()
    command = shlex.split((target/"link.txt").read_text())
    position, = [i for i,s in enumerate(command) if s.endswith("/visual_slam_impl.cpp.o")]
    command[position] = str(obj)
    command[command.index("-o")+1] = str(library)
    subprocess.run([s for s in command if not s.startswith("-Wl,--dependency-file=")],
                   cwd=build/"wrapper-build",check=True)
    resource = output/"share/ament_index/resource_index/rclcpp_components/isaac_ros_visual_slam"
    resource.parent.mkdir(parents=True)
    resource.write_text("nvidia::isaac_ros::visual_slam::VisualSlamNode;lib/libvisual_slam_node.so\n")
    (output/"setup.bash").write_text(f"source {shlex.quote(str(prefix/'setup.bash'))}\n"
                                     f'export AMENT_PREFIX_PATH={shlex.quote(str(output))}:"$AMENT_PREFIX_PATH"\n')
    manifest.update(trace_component_sha256=sha(library),trace_patch_sha256=sha(patch))
    (output/"manifest.json").write_text(json.dumps(manifest,indent=2)+"\n")


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    for arg in ("build", "prefix", "output"):
        cli.add_argument(arg,type=Path)
    args = cli.parse_args()
    prepare(args.build,args.prefix,args.output)
