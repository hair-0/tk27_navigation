#!/usr/bin/env python3
"""Render the README's three ROS 2 communication maps with Graphviz."""

import json
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET


HERE = Path(__file__).resolve().parent
NS = "http://www.w3.org/2000/svg"
ET.register_namespace("", NS)

WIDTH = 900
PADDING = 24
INK = "#14283a"
MUTED = "#456074"
TOPIC = "#246989"
ACTION = "#6544a5"
TF = "#087d73"
CONTROL = "#55647e"
SERVICE = "#475980"
MISSING = "#a15216"

MODE_INFO = {
    "slam": ("Online SLAM", "Live occupancy grid and map-to-odom TF from SLAM Toolbox."),
    "mapped": ("Saved-map localization", "Map Server loads the grid. AMCL localizes against it."),
    "mapless": ("Mapless navigation", "Both costmaps roll in odom. There is no map provider."),
}


def quoted(value):
    return json.dumps(value, ensure_ascii=False)


class Dot:
    def __init__(self, direction):
        self.lines = [
            "digraph nav2 {",
            "graph [rankdir=" + direction + ", bgcolor=transparent, splines=polyline,"
            " pad=0.03, nodesep=0.24, ranksep=0.34, newrank=true];",
            f'node [shape=box, style="rounded,filled", margin="0.12,0.09",'
            f' fontname="DejaVu Sans", fontsize=12, fontcolor="{INK}", penwidth=1.1];',
            'edge [fontname="DejaVu Sans", fontsize=10, arrowsize=0.66, penwidth=1.25];',
        ]

    def node(self, key, label, kind="node"):
        fill, stroke = {
            "node": ("#ffffff", "#8ca8bd"),
            "topic": ("#e8f4fb", "#6eabc4"),
            "external": ("#edf0fa", "#a0aad2"),
            "tf": ("#e8f6f1", "#7eb8a9"),
            "control": ("#eef1f7", "#9aa8bf"),
            "missing": ("#fff3df", "#c58a4c"),
        }[kind]
        self.lines.append(f'{key} [label={quoted(label)}, fillcolor="{fill}", color="{stroke}"];')

    def edge(self, source, target, label="", kind="topic", constrain=True):
        color, style, head = {
            "topic": (TOPIC, "solid", "normal"),
            "action": (ACTION, "solid", "vee"),
            "optional": (ACTION, "dashed", "vee"),
            "tf": (TF, "dashed", "open"),
            "service": (SERVICE, "dashed", "vee"),
            "control": (CONTROL, "dotted", "normal"),
            "missing": (MISSING, "dashed", "empty"),
        }[kind]
        self.lines.append(
            f'{source} -> {target} [label={quoted(label)}, color="{color}",'
            f' fontcolor="{color}", style={style}, arrowhead={head},'
            f' constraint={str(constrain).lower()}];'
        )

    def same_rank(self, *keys):
        self.lines.append("{rank=same; " + "; ".join(keys) + ";}")

    def order(self, *keys):
        self.lines.append(" -> ".join(keys) + " [style=invis, weight=12];")

    def render(self, prefix):
        result = subprocess.run(
            ["dot", "-Tsvg"], input="\n".join([*self.lines, "}"]), text=True,
            capture_output=True, check=True,
        )
        svg = ET.fromstring(result.stdout)
        _, _, width, height = map(float, svg.attrib["viewBox"].split())
        graph = svg.find(f"{{{NS}}}g")
        for item in graph.iter():
            if "id" in item.attrib:
                item.attrib["id"] = prefix + "-" + item.attrib["id"]
        return width, height, graph


def sensor_inputs():
    graph = Dot("TB")
    graph.node("lidar", "MID360 driver\n/livox_lidar_publisher", "external")
    graph.node("backend", "Lidar odometry\n/fast_lio or /kiss_icp")
    graph.node("adapter", "/base_odometry")
    graph.node("crop", "/body_crop")
    graph.node("scan_node", "/pointcloud_to_laserscan")
    graph.node("odometry", "/odometry", "topic")
    graph.node("tf", "Base TF\n/tf and /tf_static", "tf")
    graph.node("scan", "/scan", "topic")
    graph.edge("lidar", "backend", "/livox/lidar\n/livox/imu (FAST-LIO2)")
    graph.edge("backend", "adapter", "/fast_lio/odometry or\n/kiss_icp/odometry")
    graph.edge("backend", "crop", "/fast_lio/cloud_registered_body\nor /kiss_icp/cloud")
    graph.edge("adapter", "odometry")
    graph.edge("adapter", "tf", "odom → base_link\nand static mount TF", "tf")
    graph.edge("adapter", "crop", "mount TF", "tf", constrain=False)
    graph.edge("crop", "scan_node", "/slam/cloud_cropped")
    graph.edge("scan_node", "scan")
    graph.same_rank("adapter", "crop")
    graph.order("adapter", "crop")
    graph.same_rank("tf", "odometry", "scan_node")
    return graph


def mode_inputs(mode):
    graph = Dot("TB")
    global_detail = "rolling in odom (12 × 12 m)" if mode == "mapless" else "static map layer in map"
    graph.node("global_costmap", "/global_costmap/global_costmap\n" + global_detail)
    graph.node("local_costmap", "/local_costmap/local_costmap\nrolling in odom")
    graph.node("global_scan", "/global_costmap/scan\nNo publisher", "missing")
    graph.node("local_scan", "/local_costmap/scan\nNo publisher", "missing")
    graph.edge("global_scan", "global_costmap", kind="missing")
    graph.edge("local_scan", "local_costmap", kind="missing")
    graph.same_rank("global_costmap", "local_costmap")
    graph.order("global_costmap", "local_costmap")
    graph.same_rank("global_scan", "local_scan")
    if mode == "mapless":
        return graph

    graph.node("scan", "/scan", "topic")
    graph.node("base_tf", "Base TF", "tf")
    graph.node("grid", "/map\nOccupancyGrid\nReliable · transient local", "topic")
    graph.node("map_tf", "Global TF\nmap → odom", "tf")
    graph.edge("grid", "global_costmap")
    if mode == "slam":
        graph.node("slam", "/slam_toolbox")
        graph.same_rank("scan", "base_tf")
        graph.edge("scan", "slam")
        graph.edge("base_tf", "slam", "scan-time TF", "tf")
        graph.edge("slam", "grid")
        graph.edge("slam", "map_tf", "/tf", "tf")
    else:
        graph.node("file", "Saved map YAML + image", "external")
        graph.node("server", "/map_server")
        graph.node("initial_pose", "/initialpose", "topic")
        graph.node("amcl", "/amcl")
        graph.edge("file", "server", "file load", "control")
        graph.edge("server", "grid")
        graph.edge("grid", "amcl")
        graph.edge("scan", "amcl")
        graph.edge("initial_pose", "amcl", "RViz or application")
        graph.edge("base_tf", "amcl", "scan-time TF", "tf")
        graph.edge("amcl", "map_tf", "/tf", "tf")
    return graph


def navigation_actions(mode):
    graph = Dot("TB")
    goal_frame = "odom" if mode == "mapless" else "map"
    graph.node("client", "Navigation client\nGoals in " + goal_frame, "external")
    graph.node("waypoint", "/waypoint_follower")
    graph.node("navigator", "/bt_navigator\nDefault behavior trees")
    graph.node("planner", "/planner_server\nOwns global costmap")
    graph.node("smoother", "/smoother_server\nPath smoothing")
    graph.node("controller", "/controller_server\nOwns local costmap")
    graph.node("behaviors", "/behavior_server")
    graph.edge("client", "waypoint", "/follow_waypoints", "action")
    graph.edge("client", "navigator", "/navigate_to_pose\n/navigate_through_poses", "action")
    graph.edge("waypoint", "navigator", "/navigate_to_pose", "action")
    graph.edge("navigator", "planner", "/compute_path_to_pose\n/compute_path_through_poses", "action")
    graph.edge("navigator", "smoother", "/smooth_path\ncustom BT only", "optional")
    graph.edge("navigator", "controller", "/follow_path", "action")
    graph.edge("navigator", "behaviors", "/spin · /backup · /wait", "action")
    graph.same_rank("planner", "smoother", "controller", "behaviors")
    graph.order("planner", "smoother", "controller", "behaviors")
    return graph


def navigation_topics():
    graph = Dot("TB")
    graph.node("raw_global", "/global_costmap\ncostmap_raw + published_footprint", "topic")
    graph.node("odom", "/odometry", "topic")
    graph.node("missing_odom", "/odom\nNo publisher", "missing")
    graph.node("raw_local", "/local_costmap\ncostmap_raw + published_footprint", "topic")
    graph.node("smoother", "/smoother_server")
    graph.node("navigator", "/bt_navigator")
    graph.node("controller", "/controller_server")
    graph.node("behaviors", "/behavior_server")
    graph.node("commands", "/cmd_vel_nav", "topic")
    graph.node("velocity", "/velocity_smoother\nOpen loop")
    graph.node("driver", "Chassis driver", "external")
    graph.edge("raw_global", "smoother")
    graph.edge("odom", "navigator")
    graph.edge("raw_local", "behaviors")
    graph.edge("missing_odom", "controller", kind="missing")
    graph.edge("controller", "commands")
    graph.edge("behaviors", "commands")
    graph.edge("commands", "velocity")
    graph.edge("velocity", "driver", "/cmd_vel")
    graph.same_rank("raw_global", "odom", "missing_odom", "raw_local")
    graph.order("raw_global", "odom", "missing_odom", "raw_local")
    graph.same_rank("smoother", "navigator", "controller", "behaviors")
    return graph


def readiness(mode):
    graph = Dot("TB")
    sources = "/scan + /odometry + TF" if mode == "mapless" else "/scan + /odometry + /map + TF"
    graph.node("inputs", sources, "topic")
    graph.node("gate", "/wait_for_inputs\nTransient launch gate", "control")
    graph.node("servers", "Seven Nav2 nodes\nManaged together", "control")
    graph.node("lifecycle", "/lifecycle_manager_navigation", "control")
    graph.node("health", "/wait_for_nav_ready\nTransient activation check", "control")
    graph.edge("inputs", "gate")
    graph.edge("gate", "servers", "on success\nlaunch starts Nav2", "control")
    graph.edge("lifecycle", "servers", "transitions\nand /bond", "service")
    graph.edge("health", "servers", "each node's\n/get_state", "service")
    graph.same_rank("gate", "lifecycle", "health")
    graph.order("gate", "lifecycle", "health")
    if mode == "mapped":
        graph.node("localization", "/lifecycle_manager_localization", "control")
        graph.node("localizers", "/map_server + /amcl", "control")
        graph.edge("localization", "localizers", "transitions + /bond", "service")
        graph.edge("localizers", "inputs", "active before\nthe navigation gate", "control")
    return graph


def svg_element(parent, name, **attrs):
    return ET.SubElement(parent, f"{{{NS}}}{name}", {k.replace("_", "-"): str(v) for k, v in attrs.items()})


def text(parent, x, y, label, size, *, fill=INK, weight="normal"):
    svg_element(parent, "text", x=x, y=y, font_size=size, fill=fill, font_weight=weight,
                font_family="DejaVu Sans, sans-serif").text = label


def render_mode(mode):
    title, subtitle = MODE_INFO[mode]
    mode_note = {
        "slam": "SLAM Toolbox reads /scan and TF. Its map feeds the global costmap and the startup gate.",
        "mapped": "AMCL uses the saved grid, /scan, base TF, and an initial pose. It owns map → odom.",
        "mapless": "No /map or map → odom is required. The scan and base TF still feed the startup gate.",
    }[mode]
    sections = [
        ("01", "SENSORS AND BASE ODOMETRY",
         "Select one backend. With FAST-LIO2, the adapter also publishes the IMU mount transform.",
         sensor_inputs()),
        ("02", "LOCALIZATION AND COSTMAP INPUTS", mode_note, mode_inputs(mode)),
        ("03", "NAVIGATION ACTIONS",
         "The planner returns its path in the action result. The behavior tree passes it to FollowPath.",
         navigation_actions(mode)),
        ("04", "NAVIGATION TOPICS AND VELOCITY",
         "Both velocity sources feed the same smoother. The open-loop smoother does not subscribe to odometry.",
         navigation_topics()),
        ("05", "STARTUP AND LIFECYCLE",
         "TF supplies robot poses to navigation and costmaps. The gate checks that the frame chain is connected.",
         readiness(mode)),
    ]
    root = ET.Element(f"{{{NS}}}svg", {
        "width": str(WIDTH), "role": "img", "aria-labelledby": "diagram-title diagram-desc",
    })
    svg_element(root, "title", id="diagram-title").text = f"{title} — ROS 2 communication"
    svg_element(root, "desc", id="diagram-desc").text = (
        f"{subtitle} Navigation actions and velocity are shown with sensor inputs, "
        "TF, readiness, and the subscriptions with no matching publisher."
    )
    backdrop = svg_element(root, "rect", x=0, y=0, width=WIDTH, rx=18, fill="#f1f6fa")
    text(root, PADDING, 30, "TK27 NAVIGATION  /  ROS 2 HUMBLE", 12, fill=TOPIC, weight="bold")
    text(root, PADDING, 65, title, 31, weight="bold")
    text(root, PADDING, 88, subtitle, 13, fill=MUTED)
    svg_element(root, "rect", x=WIDTH - 126, y=24, width=102, height=28, rx=14, fill="#d9ecf4")
    text(root, WIDTH - 112, 43, mode, 13, fill=TOPIC, weight="bold")
    legend = (
        ("Topic", TOPIC, ""), ("Action", ACTION, ""), ("TF", TF, "6 4"),
        ("Service", SERVICE, "6 4"), ("Launch / file", CONTROL, "2 4"),
        ("No publisher", MISSING, "6 4"),
    )
    for x, (label, color, dash) in zip((24, 132, 243, 323, 429, 573), legend):
        line = svg_element(root, "line", x1=x, y1=112, x2=x + 24, y2=112,
                           stroke=color, stroke_width=2, stroke_linecap="round")
        if dash:
            line.set("stroke-dasharray", dash)
        text(root, x + 30, 116, label, 11, fill=MUTED)

    top = 132
    for number, heading, note, dot in sections:
        width, height, graph = dot.render(number)
        available = WIDTH - 2 * (PADDING + 13)
        scale = min(1.0, available / width)
        panel_height = 65 + height * scale
        svg_element(root, "rect", x=PADDING, y=top, width=WIDTH - 2 * PADDING,
                    height=f"{panel_height:.2f}", rx=12, fill="#ffffff", stroke="#d3e0ea")
        text(root, PADDING + 15, top + 25, number, 12, fill=TOPIC, weight="bold")
        text(root, PADDING + 44, top + 25, heading, 12, weight="bold")
        x = (WIDTH - width * scale) / 2
        graph.set("transform", f"translate({x:.2f} {top + 37:.2f}) scale({scale:.4f}) "
                  + graph.get("transform", ""))
        root.append(graph)
        text(root, PADDING + 15, top + panel_height - 12, note, 11.5, fill=MUTED)
        top += panel_height + 12
    text(root, PADDING, top + 7,
         "Single-robot profile · root namespace · external odometry. Dashed purple action is optional.",
         10.5, fill=MUTED)
    height = round(top + 21, 2)
    root.set("height", str(height))
    root.set("viewBox", f"0 0 {WIDTH} {height}")
    backdrop.set("height", str(height))
    ET.indent(root, space="  ")
    return ET.tostring(root, encoding="unicode") + "\n"


def main():
    for mode in MODE_INFO:
        (HERE / f"nav2-{mode}.svg").write_text(render_mode(mode), encoding="utf-8")


if __name__ == "__main__":
    main()
