#!/usr/bin/env python3
"""Render the English and Simplified Chinese ROS 2 diagrams with Graphviz."""

from functools import partial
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
EN_FONT = "DejaVu Sans"
ZH_FONT = (
    f"{EN_FONT}, Noto Sans CJK SC, Noto Sans SC, PingFang SC, Microsoft YaHei, "
    "AR PL UMing CN"
)

MODE_INFO = {
    "slam": (
        ("Online SLAM", "在线建图"),
        ("Live occupancy grid and map-to-odom TF from SLAM Toolbox.",
         "SLAM Toolbox 发布实时占据栅格地图及 map → odom 变换。"),
    ),
    "mapped": (
        ("Saved-map localization", "已有地图定位"),
        ("Map Server loads the grid. AMCL localizes against it.",
         "地图服务器加载栅格地图，AMCL 基于该地图定位。"),
    ),
    "mapless": (
        ("Mapless navigation", "无图导航"),
        ("Both costmaps roll in odom. There is no map provider.",
         "两个代价地图都在 odom 坐标系中滚动，无节点发布地图。"),
    ),
}


def quoted(value):
    return json.dumps(value, ensure_ascii=False)


class Dot:
    def __init__(self, direction, font):
        self.lines = [
            "digraph nav2 {",
            "graph [rankdir=" + direction + ", bgcolor=transparent, splines=polyline,"
            " pad=0.03, nodesep=0.24, ranksep=0.34, newrank=true];",
            f'node [shape=box, style="rounded,filled", margin="0.12,0.09",'
            f' fontname="{font}", fontsize=12, fontcolor="{INK}", penwidth=1.1];',
            f'edge [fontname="{font}", fontsize=10, arrowsize=0.66, penwidth=1.25];',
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
            ["dot", "-Tsvg"], input="\n".join([*self.lines, "}"]), encoding="utf-8",
            capture_output=True, check=True,
        )
        svg = ET.fromstring(result.stdout)
        _, _, width, height = map(float, svg.attrib["viewBox"].split())
        graph = svg.find(f"{{{NS}}}g")
        for item in graph.iter():
            if "id" in item.attrib:
                item.attrib["id"] = prefix + "-" + item.attrib["id"]
        return width, height, graph


def sensor_inputs(graph, tr):
    graph.node("lidar", tr("MID360 driver", "MID360 驱动") + "\n/livox_lidar_publisher", "external")
    either = tr("or", "或")
    graph.node("backend", tr("Lidar odometry", "激光里程计") + f"\n/fast_lio {either} /kiss_icp")
    graph.node("adapter", "/base_odometry")
    graph.node("crop", "/body_crop")
    graph.node("scan_node", "/pointcloud_to_laserscan")
    graph.node("odometry", "/odometry", "topic")
    graph.node("tf", tr("Base TF", "底盘 TF") + "\n/tf " + tr("and", "和") + " /tf_static", "tf")
    graph.node("scan", "/scan", "topic")
    graph.edge("lidar", "backend", "/livox/lidar\n/livox/imu (FAST-LIO2)")
    graph.edge("backend", "adapter", f"/fast_lio/odometry {either}\n/kiss_icp/odometry")
    graph.edge("backend", "crop", f"/fast_lio/cloud_registered_body\n{either} /kiss_icp/cloud")
    graph.edge("adapter", "odometry")
    graph.edge("adapter", "tf", "odom → base_link\n" + tr("and static mount TF", "及静态安装 TF"), "tf")
    graph.edge("adapter", "crop", tr("mount TF", "安装 TF"), "tf", constrain=False)
    graph.edge("crop", "scan_node", "/slam/cloud_cropped")
    graph.edge("scan_node", "scan")
    graph.same_rank("adapter", "crop")
    graph.order("adapter", "crop")
    graph.same_rank("tf", "odometry", "scan_node")
    return graph


def mode_inputs(mode, graph, tr):
    rolling = tr("rolling in odom", "在 odom 中滚动")
    global_detail = (rolling + " (12 × 12 m)" if mode == "mapless"
                     else tr("static map layer in map", "map 坐标系下的静态地图层"))
    missing = tr("No publisher", "无匹配发布者")
    graph.node("global_costmap", "/global_costmap/global_costmap\n" + global_detail)
    graph.node("local_costmap", "/local_costmap/local_costmap\n" + rolling)
    graph.node("global_scan", "/global_costmap/scan\n" + missing, "missing")
    graph.node("local_scan", "/local_costmap/scan\n" + missing, "missing")
    graph.edge("global_scan", "global_costmap", kind="missing")
    graph.edge("local_scan", "local_costmap", kind="missing")
    graph.same_rank("global_costmap", "local_costmap")
    graph.order("global_costmap", "local_costmap")
    graph.same_rank("global_scan", "local_scan")
    if mode == "mapless":
        return graph

    graph.node("scan", "/scan", "topic")
    graph.node("base_tf", tr("Base TF", "底盘 TF"), "tf")
    graph.node("grid", "/map\nOccupancyGrid\n" + tr("Reliable · transient local", "可靠 · 瞬态本地"), "topic")
    graph.node("map_tf", tr("Global TF", "全局 TF") + "\nmap → odom", "tf")
    graph.edge("grid", "global_costmap")
    scan_tf = tr("scan-time TF", "扫描时刻的 TF")
    if mode == "slam":
        graph.node("slam", "/slam_toolbox")
        graph.same_rank("scan", "base_tf")
        graph.edge("scan", "slam")
        graph.edge("base_tf", "slam", scan_tf, "tf")
        graph.edge("slam", "grid")
        graph.edge("slam", "map_tf", "/tf", "tf")
    else:
        graph.node("file", tr("Saved map YAML + image", "已保存的地图 YAML 与图像"), "external")
        graph.node("server", "/map_server")
        graph.node("initial_pose", "/initialpose", "topic")
        graph.node("amcl", "/amcl")
        graph.edge("file", "server", tr("file load", "读取文件"), "control")
        graph.edge("server", "grid")
        graph.edge("grid", "amcl")
        graph.edge("scan", "amcl")
        graph.edge("initial_pose", "amcl", tr("RViz or application", "RViz 或应用程序"))
        graph.edge("base_tf", "amcl", scan_tf, "tf")
        graph.edge("amcl", "map_tf", "/tf", "tf")
    return graph


def navigation_actions(mode, graph, tr):
    goal_frame = "odom" if mode == "mapless" else "map"
    graph.node("client", tr("Navigation client", "导航客户端") + "\n"
               + tr("Goals in {}", "目标坐标系为 {}").format(goal_frame), "external")
    graph.node("waypoint", "/waypoint_follower")
    graph.node("navigator", "/bt_navigator\n" + tr("Default behavior trees", "默认行为树"))
    graph.node("planner", "/planner_server\n" + tr("Owns global costmap", "管理全局代价地图"))
    graph.node("smoother", "/smoother_server\n" + tr("Path smoothing", "路径平滑"))
    graph.node("controller", "/controller_server\n" + tr("Owns local costmap", "管理局部代价地图"))
    graph.node("behaviors", "/behavior_server")
    graph.edge("client", "waypoint", "/follow_waypoints", "action")
    graph.edge("client", "navigator", "/navigate_to_pose\n/navigate_through_poses", "action")
    graph.edge("waypoint", "navigator", "/navigate_to_pose", "action")
    graph.edge("navigator", "planner", "/compute_path_to_pose\n/compute_path_through_poses", "action")
    graph.edge("navigator", "smoother", "/smooth_path\n" + tr("custom BT only", "仅自定义行为树"), "optional")
    graph.edge("navigator", "controller", "/follow_path", "action")
    graph.edge("navigator", "behaviors", "/spin · /backup · /wait", "action")
    graph.same_rank("planner", "smoother", "controller", "behaviors")
    graph.order("planner", "smoother", "controller", "behaviors")
    return graph


def navigation_topics(graph, tr):
    graph.node("raw_global", "/global_costmap\ncostmap_raw + published_footprint", "topic")
    graph.node("odom", "/odometry", "topic")
    graph.node("missing_odom", "/odom\n" + tr("No publisher", "无匹配发布者"), "missing")
    graph.node("raw_local", "/local_costmap\ncostmap_raw + published_footprint", "topic")
    graph.node("smoother", "/smoother_server")
    graph.node("navigator", "/bt_navigator")
    graph.node("controller", "/controller_server")
    graph.node("behaviors", "/behavior_server")
    graph.node("commands", "/cmd_vel_nav", "topic")
    graph.node("velocity", "/velocity_smoother\n" + tr("Open loop", "开环"))
    graph.node("driver", tr("Chassis driver", "底盘驱动"), "external")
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


def readiness(mode, graph, tr):
    sources = "/scan + /odometry + TF" if mode == "mapless" else "/scan + /odometry + /map + TF"
    graph.node("inputs", sources, "topic")
    graph.node("gate", "/wait_for_inputs\n" + tr("Transient launch gate", "临时启动检查"), "control")
    graph.node("servers", tr("Seven Nav2 nodes\nManaged together", "7 个 Nav2 节点\n统一管理"), "control")
    graph.node("lifecycle", "/lifecycle_manager_navigation", "control")
    graph.node("health", "/wait_for_nav_ready\n" + tr("Transient activation check", "临时激活检查"), "control")
    graph.edge("inputs", "gate")
    graph.edge("gate", "servers", tr("on success\nlaunch starts Nav2", "检查通过后\n启动 Nav2"), "control")
    transitions = tr("transitions", "生命周期切换")
    graph.edge("lifecycle", "servers", transitions + "\n" + tr("and", "及") + " /bond", "service")
    graph.edge("health", "servers", tr("each node's", "查询每个节点") + "\n/get_state", "service")
    graph.same_rank("gate", "lifecycle", "health")
    graph.order("gate", "lifecycle", "health")
    if mode == "mapped":
        graph.node("localization", "/lifecycle_manager_localization", "control")
        graph.node("localizers", "/map_server + /amcl", "control")
        graph.edge("localization", "localizers", transitions + " + /bond", "service")
        graph.edge("localizers", "inputs", tr("active before\nthe navigation gate", "在导航启动检查前\n完成激活"),
                   "control")
    return graph


def svg_element(parent, name, **attrs):
    return ET.SubElement(parent, f"{{{NS}}}{name}", {k.replace("_", "-"): str(v) for k, v in attrs.items()})


def text(parent, x, y, label, size, *, font_family, fill=INK, weight="normal"):
    svg_element(parent, "text", x=x, y=y, font_size=size, fill=fill, font_weight=weight,
                font_family=font_family).text = label


def render_mode(mode, *, chinese=False):
    def tr(english, simplified_chinese):
        return simplified_chinese if chinese else english

    font_family = (ZH_FONT if chinese else EN_FONT) + ", sans-serif"
    draw_text = partial(text, font_family=font_family)

    def panel():
        return Dot("TB", font_family if chinese else EN_FONT)

    title, subtitle = (tr(*label) for label in MODE_INFO[mode])
    mode_note = tr(*{
        "slam": ("SLAM Toolbox reads /scan and TF. Its map feeds the global costmap and the startup gate.",
                 "SLAM Toolbox 读取 /scan 和 TF，生成的地图用于全局代价地图和启动检查。"),
        "mapped": ("AMCL uses the saved grid, /scan, base TF, and an initial pose. It owns map → odom.",
                   "AMCL 使用已保存的栅格地图、/scan、底盘 TF 和初始位姿，负责发布 map → odom。"),
        "mapless": ("No /map or map → odom is required. The scan and base TF still feed the startup gate.",
                    "无需 /map 或 map → odom，启动检查仍使用扫描和底盘 TF。"),
    }[mode])
    sections = [
        ("01", tr("SENSORS AND BASE ODOMETRY", "传感器与底盘里程计"),
         tr("Select one backend. With FAST-LIO2, the adapter also publishes the IMU mount transform.",
            "选择一种里程计后端。使用 FAST-LIO2 时，适配器还会发布 IMU 安装变换。"),
         sensor_inputs(panel(), tr)),
        ("02", tr("LOCALIZATION AND COSTMAP INPUTS", "定位与代价地图输入"),
         mode_note, mode_inputs(mode, panel(), tr)),
        ("03", tr("NAVIGATION ACTIONS", "导航动作"),
         tr("The planner returns its path in the action result. The behavior tree passes it to FollowPath.",
            "规划器在动作结果中返回路径，行为树将路径传给 FollowPath。"),
         navigation_actions(mode, panel(), tr)),
        ("04", tr("NAVIGATION TOPICS AND VELOCITY", "导航话题与速度指令"),
         tr("Both velocity sources feed the same smoother. The open-loop smoother does not subscribe to odometry.",
            "两路速度指令进入同一个平滑器。开环平滑器不订阅里程计。"),
         navigation_topics(panel(), tr)),
        ("05", tr("STARTUP AND LIFECYCLE", "启动与生命周期"),
         tr("TF supplies robot poses to navigation and costmaps. The gate checks that the frame chain is connected.",
            "导航和代价地图通过 TF 获取机器人位姿。启动检查确认坐标系之间的变换链连通。"),
         readiness(mode, panel(), tr)),
    ]
    root = ET.Element(f"{{{NS}}}svg", {
        "width": str(WIDTH), "role": "img", "aria-labelledby": "diagram-title diagram-desc",
    })
    if chinese:
        root.set("{http://www.w3.org/XML/1998/namespace}lang", "zh-CN")
    svg_element(root, "title", id="diagram-title").text = title + tr(
        " — ROS 2 communication", " — ROS 2 节点通信图",
    )
    svg_element(root, "desc", id="diagram-desc").text = subtitle + tr(
        " Navigation actions and velocity are shown with sensor inputs, "
        "TF, readiness, and the subscriptions with no matching publisher.",
        "图中展示传感器输入、导航动作、速度指令、TF、启动检查以及无匹配发布者的订阅。",
    )
    backdrop = svg_element(root, "rect", x=0, y=0, width=WIDTH, rx=18, fill="#f1f6fa")
    draw_text(root, PADDING, 30, tr("TK27 NAVIGATION  /  ROS 2 HUMBLE", "TK27 导航  /  ROS 2 HUMBLE"),
              12, fill=TOPIC, weight="bold")
    draw_text(root, PADDING, 65, title, 31, weight="bold")
    draw_text(root, PADDING, 88, subtitle, 13, fill=MUTED)
    svg_element(root, "rect", x=WIDTH - 126, y=24, width=102, height=28, rx=14, fill="#d9ecf4")
    draw_text(root, WIDTH - 112, 43, mode, 13, fill=TOPIC, weight="bold")
    legend = (
        (tr("Topic", "话题"), TOPIC, ""), (tr("Action", "动作"), ACTION, ""), ("TF", TF, "6 4"),
        (tr("Service", "服务"), SERVICE, "6 4"), (tr("Launch / file", "启动 / 文件"), CONTROL, "2 4"),
        (tr("No publisher", "无匹配发布者"), MISSING, "6 4"),
    )
    for x, (label, color, dash) in zip((24, 132, 243, 323, 429, 573), legend):
        line = svg_element(root, "line", x1=x, y1=112, x2=x + 24, y2=112,
                           stroke=color, stroke_width=2, stroke_linecap="round")
        if dash:
            line.set("stroke-dasharray", dash)
        draw_text(root, x + 30, 116, label, 11, fill=MUTED)

    top = 132
    for number, heading, note, dot in sections:
        width, height, graph = dot.render(number)
        available = WIDTH - 2 * (PADDING + 13)
        scale = min(1.0, available / width)
        panel_height = 65 + height * scale
        svg_element(root, "rect", x=PADDING, y=top, width=WIDTH - 2 * PADDING,
                    height=f"{panel_height:.2f}", rx=12, fill="#ffffff", stroke="#d3e0ea")
        draw_text(root, PADDING + 15, top + 25, number, 12, fill=TOPIC, weight="bold")
        draw_text(root, PADDING + 44, top + 25, heading, 12, weight="bold")
        x = (WIDTH - width * scale) / 2
        graph.set("transform", f"translate({x:.2f} {top + 37:.2f}) scale({scale:.4f}) "
                  + graph.get("transform", ""))
        root.append(graph)
        draw_text(root, PADDING + 15, top + panel_height - 12, note, 11.5, fill=MUTED)
        top += panel_height + 12
    draw_text(root, PADDING, top + 7,
              tr("Single-robot profile · root namespace · external odometry. Dashed purple action is optional.",
                 "单机器人配置 · 根命名空间 · 外部里程计。紫色虚线表示可选动作。"),
              10.5, fill=MUTED)
    height = round(top + 21, 2)
    root.set("height", str(height))
    root.set("viewBox", f"0 0 {WIDTH} {height}")
    backdrop.set("height", str(height))
    ET.indent(root, space="  ")
    return ET.tostring(root, encoding="unicode") + "\n"


def main():
    for mode in MODE_INFO:
        for suffix, chinese in (("", False), (".zh-CN", True)):
            (HERE / f"nav2-{mode}{suffix}.svg").write_text(render_mode(mode, chinese=chinese), encoding="utf-8")


if __name__ == "__main__":
    main()
