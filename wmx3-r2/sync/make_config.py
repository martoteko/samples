"""Writes the configuration of WMX R2 for a second machine next to the arm, from the CR3A example of WMX R2.

Usage: python3 make_config.py <kind> <directory>
  table        axes 0-5 are the arm and axes 6-7 an XY table [m], all in one trajectory controller
  table-split  the table has its own trajectory controller (needs wmx-r2-sync.patch)
  table-nine   nine axes in one controller, to see that WMX R2 refuses them
  twin         axes 0-5 and 6-11 are two arms, started in the same cycle (needs wmx-r2-sync.patch)
  twin-free    the same two arms without the common start (needs wmx-r2-sync.patch)
"""
import re
import sys
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory

ARM = [f"joint{i}" for i in range(1, 7)]
TABLE = ["table_x", "table_y"]
LEFT = [f"left_joint{i}" for i in range(1, 7)]
RIGHT = [f"right_joint{i}" for i in range(1, 7)]


def axis_parameters(text, twin):
    """The table axes are copies of axis 5 that count in metres, and the second arm is a copy of the first one."""
    blocks = {int(m[1]): m for m in re.finditer(r'[ \t]*<AxisParameters Axis="(\d+)">.*?</AxisParameters>\n', text, re.S)}
    for axis in sorted(blocks, reverse=True):
        if not 6 <= axis < 12:
            continue
        source = axis - 6 if twin else 5
        block = blocks[source][0].replace(f'Axis="{source}"', f'Axis="{axis}"', 1)
        if not twin:
            block = re.sub(r"(<AxisGearRatioNumerator>)[^<]*", r"\g<1>10000000.000000", block)
            block = re.sub(r"(<AxisGearRatioDenominator>)[^<]*", r"\g<1>1.000000", block)
        text = text[:blocks[axis].start()] + block + text[blocks[axis].end():]
    return text


class Dumper(yaml.SafeDumper):
    def ignore_aliases(self, data):
        return True


def main():
    kind, directory = sys.argv[1], Path(sys.argv[2])
    share = Path(get_package_share_directory("wmx_r2_package")) / "example"
    config = yaml.safe_load((share / "cr3a_manipulator_config.yaml").read_text())
    nodes = {name: node["ros__parameters"] for name, node in config.items()}
    twin = kind.startswith("twin")
    names = LEFT + RIGHT if twin else ARM + TABLE + (["ninth"] if kind == "table-nine" else [])

    first = nodes["joint_trajectory_controller"]
    nodes["joint_state_broadcaster"].update(joint_axes=list(range(len(names))), joint_name=names)
    if kind in ("table", "table-nine"):
        first.update(joint_axes=list(range(len(names))), joint_name=names)
        single = dict(joint_axes=list(range(6)), joint_name=ARM)
    else:
        second = dict(joint_axes=list(range(6, len(names))), joint_name=names[6:], spline_channel=1)
        first.update(joint_axes=list(range(6)), joint_name=names[:6], spline_channel=0)
        first["joint_trajectory_action"] = f"/{'left' if twin else 'arm'}/follow_joint_trajectory"
        second["joint_trajectory_action"] = f"/{'right' if twin else 'table'}/follow_joint_trajectory"
        if kind == "twin":
            first.update(sync_ready_bit=[0, 0], sync_partner_bit=[0, 1], sync_partner_axes=second["joint_axes"])
            second.update(sync_ready_bit=[0, 1], sync_partner_bit=[0, 0], sync_partner_axes=first["joint_axes"])
        config["second_trajectory_controller"] = {"ros__parameters": second}
        managed = nodes["wmx_lifecycle_manager_node"]["managed_nodes"]
        managed.insert(managed.index("joint_trajectory_controller") + 1, "second_trajectory_controller")
        nodes["wmx_core_motion_node"]["motion_controllers"].append("second_trajectory_controller")
        single = dict(joint_axes=list(range(6)), joint_name=names[:6])
    nodes["joint_position_controller"].update(single)

    directory.mkdir(parents=True, exist_ok=True)
    (directory / f"{kind}.yaml").write_text(yaml.dump(config, Dumper=Dumper, sort_keys=False, default_flow_style=None, width=200))
    (directory / f"{kind}.xml").write_text(axis_parameters((share / "cr3a_wmx_parameters.xml").read_text(), twin))


main()
