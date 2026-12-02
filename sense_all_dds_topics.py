#!/usr/bin/env python3
"""
Decouvre et liste les topics et endpoints DDS / ROS 2 actifs sur un domaine.

Parametres principaux :
  --domain-id / --id : Identifiant du domaine DDS / ROS_DOMAIN_ID (defaut : ROS_DOMAIN_ID ou 42).
  --duration         : Duree d'ecoute Cyclone DDS en secondes (defaut : 15.0).
  --use-xml          : Active la generation d'un fichier cyclonedds.xml temporaire
                       (defaut : actif).
  --no-xml           : Desactive le XML temporaire (utilise CYCLONEDDS_URI existant
                       ou la configuration par defaut).
  --peers            : Adresses IP des pairs unicast (utilises avec --use-xml).
  --allow-multicast  : Autorise le multicast dans le XML genere (defaut : false).
  --interface        : Nom d'interface reseau a specifier dans <General><Interfaces>.
  --show-subs        : Affiche aussi les souscriptions (DataReaders) en plus des publications.
  --ros2-fallback    : Repli vers la CLI `ros2` (`auto` | `always` | `never`, defaut : `auto`).
                       En mode `auto`, interroge `ros2` si `cyclonedds` est absent ou
                       si aucun endpoint DDS n'a ete detecte pendant `--duration`.

Exemples d'utilisation :
  python3 sense_all_dds_topics.py --domain-id 42 --duration 15
  python3 sense_all_dds_topics.py --domain-id 42 --use-xml --peers 10.13.0.3 10.13.0.5 --show-subs
  python3 sense_all_dds_topics.py --domain-id 42 --no-xml --ros2-fallback always
"""

from __future__ import annotations

import argparse
import os
import shutil
import subprocess
import tempfile
import time
from typing import Dict, List, Optional, Set, Tuple


def build_cyclonedds_xml(
    peers: List[str],
    allow_multicast: bool = False,
    interface_name: Optional[str] = None,
) -> str:
    mcast_str = "true" if allow_multicast else "false"
    peer_lines = "\n".join(f'        <Peer address="{p}"/>' for p in peers)
    iface_block = ""
    if interface_name:
        iface_block = (
            "\n      <Interfaces>\n"
            f'        <NetworkInterface name="{interface_name}"/>\n'
            "      </Interfaces>"
        )

    peers_block = f"\n      <Peers>\n{peer_lines}\n      </Peers>" if peers else ""

    return f"""<?xml version="1.0" encoding="UTF-8" ?>
<CycloneDDS xmlns="https://cdds.io/config"
            xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance"
            xsi:schemaLocation="https://cdds.io/config
                                https://raw.githubusercontent.com/eclipse-cyclonedds/cyclonedds/master/etc/cyclonedds.xsd">
  <Domain id="any">
    <General>
      <AllowMulticast>{mcast_str}</AllowMulticast>{iface_block}
    </General>
    <Discovery>{peers_block}
      <ParticipantIndex>auto</ParticipantIndex>
    </Discovery>
  </Domain>
</CycloneDDS>
"""


def setup_cyclonedds_env(
    use_xml: bool,
    peers: List[str],
    allow_multicast: bool,
    interface_name: Optional[str],
) -> Optional[str]:
    """Configure CYCLONEDDS_URI si use_xml est actif et retourne le chemin du fichier temp."""
    if not use_xml:
        existing_uri = os.environ.get("CYCLONEDDS_URI")
        print(f"[*] Mode XML : DESACTIVE (CYCLONEDDS_URI={existing_uri or 'par defaut'})")
        return None

    xml_content = build_cyclonedds_xml(
        peers=peers,
        allow_multicast=allow_multicast,
        interface_name=interface_name,
    )
    fd, tmp_path = tempfile.mkstemp(prefix="cyclonedds_", suffix=".xml")
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            f.write(xml_content)
    except Exception:
        if os.path.exists(tmp_path):
            os.remove(tmp_path)
        raise

    os.environ["CYCLONEDDS_URI"] = f"file://{tmp_path}"
    print(f"[*] Mode XML : ACTIF -> {tmp_path}")
    print(f"[*] Peers    : {peers if peers else '(aucun)'} | AllowMulticast={allow_multicast}")
    return tmp_path


def collect_endpoints_cyclonedds(
    domain_id: int,
    duration: float,
    show_subs: bool = False,
) -> Tuple[Dict[Tuple[str, str], Set[str]], Dict[Tuple[str, str], Set[str]]]:
    from cyclonedds.builtin import BuiltinTopicDcpsPublication, BuiltinTopicDcpsSubscription
    from cyclonedds.domain import DomainParticipant
    from cyclonedds.sub import DataReader

    dp = DomainParticipant(domain_id)
    pub_reader = DataReader(dp, BuiltinTopicDcpsPublication)
    sub_reader = DataReader(dp, BuiltinTopicDcpsSubscription) if show_subs else None

    pubs: Dict[Tuple[str, str], Set[str]] = {}
    subs: Dict[Tuple[str, str], Set[str]] = {}

    deadline = time.monotonic() + duration
    while time.monotonic() < deadline:
        for sample in pub_reader.take(N=128):
            topic_name = getattr(sample, "topic_name", "<unknown>")
            type_name = getattr(sample, "type_name", "<unknown>")
            key_hex = bytes(getattr(sample, "key", b"")).hex() or "n/a"
            pubs.setdefault((topic_name, type_name), set()).add(key_hex)

        if sub_reader is not None:
            for sample in sub_reader.take(N=128):
                topic_name = getattr(sample, "topic_name", "<unknown>")
                type_name = getattr(sample, "type_name", "<unknown>")
                key_hex = bytes(getattr(sample, "key", b"")).hex() or "n/a"
                subs.setdefault((topic_name, type_name), set()).add(key_hex)

        time.sleep(0.1)

    return pubs, subs


def query_ros2_cli(domain_id: int) -> Optional[str]:
    """Interroge `ros2 node list` et `ros2 topic list -t` si ROS 2 est disponible."""
    ros_setup = "/opt/ros/humble/setup.bash"
    has_ros2 = shutil.which("ros2") is not None or os.path.isfile(ros_setup)
    if not has_ros2:
        return None

    env = os.environ.copy()
    env["ROS_DOMAIN_ID"] = str(domain_id)

    cmd = (
        f"if [ -f {ros_setup} ]; then . {ros_setup}; fi && "
        "echo '=== ROS 2 Nodes ===' && (ros2 node list 2>&1 || true) && "
        "echo '=== ROS 2 Topics (-t) ===' && (ros2 topic list -t 2>&1 || true)"
    )
    proc = subprocess.run(
        ["bash", "-c", cmd],
        env=env,
        text=True,
        capture_output=True,
        timeout=15,
    )
    output = (proc.stdout + ("\n" + proc.stderr if proc.stderr.strip() else "")).strip()
    return output or None


def print_dds_results(
    pubs: Dict[Tuple[str, str], Set[str]],
    subs: Dict[Tuple[str, str], Set[str]],
    show_subs: bool,
) -> None:
    print(f"\n=== Publications / Topics ({len(pubs)}) ===")
    if not pubs:
        print("  Aucun topic publie detecte.")
    else:
        for (topic, tname), keys in sorted(pubs.items()):
            print(f"  Topic : {topic}")
            print(f"    Type : {tname} | Endpoints : {len(keys)}")

    if show_subs:
        print(f"\n=== Souscriptions ({len(subs)}) ===")
        if not subs:
            print("  Aucune souscription detectee.")
        else:
            for (topic, tname), keys in sorted(subs.items()):
                print(f"  Topic : {topic}")
                print(f"    Type : {tname} | Endpoints : {len(keys)}")


def main() -> None:
    env_domain = os.environ.get("ROS_DOMAIN_ID")
    default_domain = int(env_domain) if (env_domain and env_domain.isdigit()) else 42

    parser = argparse.ArgumentParser(
        description="Decouvre et liste les topics DDS / ROS 2 actifs sur un domaine."
    )
    parser.add_argument(
        "--domain-id",
        "--id",
        dest="domain_id",
        type=int,
        default=default_domain,
        help=f"DDS Domain ID / ROS_DOMAIN_ID (defaut: {default_domain})",
    )
    parser.add_argument(
        "--duration",
        type=float,
        default=15.0,
        help="Duree d'ecoute Cyclone DDS en secondes (defaut: 15.0)",
    )

    xml_group = parser.add_mutually_exclusive_group()
    xml_group.add_argument(
        "--use-xml",
        dest="use_xml",
        action="store_true",
        help="Active le fichier cyclonedds.xml temporaire avec les peers specifies",
    )
    xml_group.add_argument(
        "--no-xml",
        dest="use_xml",
        action="store_false",
        help="Desactive le fichier cyclonedds.xml temporaire",
    )
    parser.set_defaults(use_xml=True)

    parser.add_argument(
        "--peers",
        nargs="+",
        default=["10.13.0.3", "10.13.0.5"],
        help="Adresses IP des pairs unicast (defaut: 10.13.0.3 10.13.0.5)",
    )
    parser.add_argument(
        "--allow-multicast",
        action="store_true",
        help="Active AllowMulticast dans le XML genere (defaut: false)",
    )
    parser.add_argument(
        "--interface",
        default=None,
        help="Interface reseau a forcer dans le XML (optionnel)",
    )
    parser.add_argument(
        "--show-subs",
        action="store_true",
        help="Affiche egalement les souscriptions (DataReaders)",
    )
    parser.add_argument(
        "--ros2-fallback",
        choices=["auto", "always", "never"],
        default="auto",
        help="Repli vers la CLI `ros2` (`auto` | `always` | `never`, defaut: auto)",
    )

    args = parser.parse_args()

    tmp_xml = setup_cyclonedds_env(
        use_xml=args.use_xml,
        peers=args.peers,
        allow_multicast=args.allow_multicast,
        interface_name=args.interface,
    )

    cyclonedds_ok = False
    pubs: Dict[Tuple[str, str], Set[str]] = {}
    subs: Dict[Tuple[str, str], Set[str]] = {}

    try:
        try:
            print(
                f"[*] Ecoute des endpoints DDS sur domain_id={args.domain_id} "
                f"pendant {args.duration}s..."
            )
            pubs, subs = collect_endpoints_cyclonedds(
                domain_id=args.domain_id,
                duration=args.duration,
                show_subs=args.show_subs,
            )
            cyclonedds_ok = True
            print_dds_results(pubs, subs, args.show_subs)
        except ModuleNotFoundError:
            print("[!] Module Python 'cyclonedds' non installe dans cet environnement.")

        should_run_ros2 = args.ros2_fallback == "always" or (
            args.ros2_fallback == "auto" and (not cyclonedds_ok or (not pubs and not subs))
        )

        if should_run_ros2:
            print(f"\n[*] Interrogation ROS 2 CLI (ROS_DOMAIN_ID={args.domain_id})...")
            ros2_out = query_ros2_cli(args.domain_id)
            if ros2_out:
                print(ros2_out)
            else:
                print("  Outil `ros2` non disponible ou aucune sortie retournée.")
    finally:
        if tmp_xml and os.path.exists(tmp_xml):
            try:
                os.remove(tmp_xml)
            except OSError:
                pass


if __name__ == "__main__":
    main()