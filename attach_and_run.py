#!/usr/bin/env python3
"""
Lance un conteneur ephemeron attache au reseau Docker `simulator` avec une IP fixe,
configure Cyclone DDS en unicast, installe `ros-humble-rmw-cyclonedds-cpp` si besoin,
source `/opt/ros/humble/setup.bash` et execute un script Python dans `/work`.

python3 .\attach_and_run.py --ip 10.13.0.10 simulator .\sense_all_dds_topics.py -- --domain-id 42 --duration 10 --no-xml --ros2-fallback always
"""

from __future__ import annotations

import argparse
import os
import shlex
import subprocess
import sys
import tempfile
from pathlib import Path
from typing import List, Optional


def build_cyclonedds_xml(peers: List[str], allow_multicast: bool = False) -> str:
    mcast_str = "true" if allow_multicast else "false"
    peer_lines = "\n".join(f'        <Peer address="{p}"/>' for p in peers)
    peers_block = f"\n      <Peers>\n{peer_lines}\n      </Peers>" if peers else ""
    return f"""<?xml version="1.0" encoding="UTF-8"?>
<CycloneDDS xmlns="https://cdds.io/config">
  <Domain id="any">
    <General>
      <AllowMulticast>{mcast_str}</AllowMulticast>
    </General>
    <Discovery>{peers_block}
    </Discovery>
  </Domain>
</CycloneDDS>
"""


def get_subnet_info(network_name: str) -> tuple[str, str]:
    out = subprocess.check_output(
        ["docker", "network", "inspect", network_name, "--format",
         "{{range .IPAM.Config}}{{.Subnet}}|{{.Gateway}}{{end}}"],
        text=True,
    ).strip()
    if not out or "|" not in out:
        return "inconnue", "inconnue"
    subnet, gw = out.split("|", 1)
    return subnet or "inconnue", gw or "inconnue"


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Execute un script Python dans un conteneur attache au reseau Docker simulator."
    )
    parser.add_argument("--ip", required=True, help="Adresse IP statique sur le reseau (ex: 10.13.0.10)")
    parser.add_argument(
        "--image",
        default="osrf/ros:humble-desktop",
        help="Image Docker a utiliser (defaut: osrf/ros:humble-desktop)",
    )
    parser.add_argument(
        "--domain-id",
        type=int,
        default=42,
        help="Valeur de ROS_DOMAIN_ID a exporter (defaut: 42)",
    )
    parser.add_argument(
        "--peers",
        nargs="+",
        default=["10.13.0.3", "10.13.0.5"],
        help="Liste des pairs unicast Cyclone DDS (defaut: 10.13.0.3 10.13.0.5)",
    )
    parser.add_argument(
        "--allow-multicast",
        action="store_true",
        help="Autorise le multicast dans cyclonedds.xml (defaut: false)",
    )
    parser.add_argument(
        "--no-rmw-install",
        action="store_true",
        help="Ne pas installer ros-humble-rmw-cyclonedds-cpp via apt-get",
    )
    parser.add_argument(
        "--pip",
        nargs="+",
        default=[],
        help="Paquets Python additionnels a installer avec pip3",
    )
    parser.add_argument(
        "--caps",
        nargs="+",
        default=["NET_ADMIN", "NET_RAW"],
        help="Capacites Linux ajoutees au conteneur (defaut: NET_ADMIN NET_RAW)",
    )
    parser.add_argument("--name", default=None, help="Nom optionnel du conteneur")
    parser.add_argument("network", help="Nom du reseau Docker (ex: simulator)")
    parser.add_argument("script", help="Chemin local du script Python a executer")
    parser.add_argument("script_args", nargs=argparse.REMAINDER, help="Arguments passes au script (-- ...)")

    args = parser.parse_args()

    script_path = Path(args.script).resolve()
    if not script_path.is_file():
        print(f"[!] Script introuvable : {script_path}", file=sys.stderr)
        return 1

    work_dir = script_path.parent
    script_in_work = f"/work/{script_path.name}"

    script_args = list(args.script_args)
    if script_args and script_args[0] == "--":
        script_args = script_args[1:]

    subnet, gw = get_subnet_info(args.network)
    print(f"[*] Reseau      : {args.network} ({subnet}, gw={gw})")
    print(f"[*] IP choisie  : {args.ip}")
    print(f"[*] Script      : {script_in_work} {' '.join(shlex.quote(a) for a in script_args)}".strip())

    xml_content = build_cyclonedds_xml(peers=args.peers, allow_multicast=args.allow_multicast)
    fd, tmp_xml = tempfile.mkstemp(prefix="cyclonedds_", suffix=".xml")
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            f.write(xml_content)

        container_xml_path = "/tmp/cyclonedds.xml"

        steps: List[str] = [
            "set -e",
            f"export ROS_DOMAIN_ID={args.domain_id}",
            "export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp",
            f"export CYCLONEDDS_URI=file://{container_xml_path}",
            "if [ -f /opt/ros/humble/setup.bash ]; then . /opt/ros/humble/setup.bash; fi",
        ]

        if not args.no_rmw_install:
            steps.append(
                "if ! ros2 pkg prefix rmw_cyclonedds_cpp >/dev/null 2>&1; then "
                "export DEBIAN_FRONTEND=noninteractive && "
                "apt-get update -qq && "
                "apt-get install -y -qq ros-humble-rmw-cyclonedds-cpp; "
                "fi"
            )

        if args.pip:
            pip_pkgs = " ".join(shlex.quote(p) for p in args.pip)
            steps.append(f"pip3 install --no-cache-dir -q {pip_pkgs}")

        quoted_args = " ".join(shlex.quote(a) for a in script_args)
        steps.append(f"exec python3 {shlex.quote(script_in_work)} {quoted_args}".strip())

        shell_cmd = " && ".join(steps)

        docker_cmd: List[str] = [
            "docker",
            "run",
            "--rm",
            "-it",
            "--network",
            args.network,
            "--ip",
            args.ip,
            "-v",
            f"{work_dir}:/work",
            "-v",
            f"{tmp_xml}:{container_xml_path}:ro",
        ]

        for cap in args.caps:
            docker_cmd.extend(["--cap-add", cap])

        if args.name:
            docker_cmd.extend(["--name", args.name])

        docker_cmd.extend([
            args.image,
            "bash",
            "-c",
            shell_cmd,
        ])

        completed = subprocess.run(docker_cmd)
        return completed.returncode
    finally:
        if os.path.exists(tmp_xml):
            try:
                os.remove(tmp_xml)
            except OSError:
                pass


if __name__ == "__main__":
    sys.exit(main())