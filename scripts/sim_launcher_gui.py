#!/usr/bin/env python3
"""WSLg 仿真启动器。"""

import argparse
import math
from pathlib import Path
import queue
import signal
import sys
import tempfile
import threading
from time import strftime
import tkinter as tk
from tkinter import messagebox, ttk
from tkinter.scrolledtext import ScrolledText

from PIL import Image, ImageTk
from indooruav_msgs.srv import RecordWaypointTransitionRequest

# Catkin's devel launcher executes this source file from a different directory.
sys.path.insert(0, str(Path(__file__).resolve().parent))
from forward_pause_config import FIELDS, MODE_KEY, STAGES
from sim_launcher_runtime import (
    CRUISE_SPEED_FIELDS, DEFAULT_MAP, DEFAULT_ROUTE, LABELS, Simulator, bounded, convert_map,
    load_cruise_speeds, map_products, save_cruise_speeds,
)


AVOIDANCE_LABELS = {"关避障": "off", "只悬停": "hover_only", "避障绕行": "stage_avoidance"}
AVOIDANCE_NAMES = {value: label for label, value in AVOIDANCE_LABELS.items()}
CORE_STATES = {
    "Await": "待机",
    "CheckBeforeTakeOff": "起飞前自检",
    "TakeOff": "起飞中",
    "Cruise": "巡航中",
    "DataCollection": "数据采集",
    "Paused": "已暂停",
    "Return": "返航中",
    "Land": "降落中",
    "Charge": "充电",
}
CRUISE_STAGES = {"ASCENT": "爬升", "ROOF_CRUISE": "车顶巡航", "DESCENT": "下降"}


class Launcher:
    def __init__(self, root, args):
        self.root = root
        self.root.title("室内无人机 · 地铁仿真")
        self.root.geometry("1160x760")
        self.root.minsize(980, 650)
        self.messages = queue.Queue()
        self.jobs = queue.Queue()
        self.busy = False
        self.projection = None
        self.preview = None
        self.preview_size = None
        self.output = self.make_output(args.workspace)
        self.sim = Simulator(args.workspace, args.px4, args.driver_workspace, self.output,
                             lambda line: self.messages.put(("log", line)))
        sys.path.insert(0, str(self.sim.paths["localize"] / "scripts"))
        from odometry_to_pixel_offline import world_to_pixel
        self.world_to_pixel = world_to_pixel
        self.map = tk.StringVar(value=DEFAULT_MAP)
        self.map_output = tk.StringVar(value="metro_new")
        self.route = tk.StringVar(value=DEFAULT_ROUTE)
        self.new_route = tk.StringVar(value=strftime("sim_%Y%m%d_%H%M%S"))
        self.interval = tk.StringVar(value="3.0")
        self.speed_preferences = self.output.parent / ".cruise-speeds.yaml"
        try:
            xy, z, yaw = load_cruise_speeds(self.speed_preferences)
        except OSError as error:
            self.sim.log(f"读取巡航速度失败 · {error}")
            xy, z, yaw = (default for _, _, default, _, _ in CRUISE_SPEED_FIELDS)
        self.xy_speed = tk.StringVar(value=f"{xy:g}")
        self.z_speed = tk.StringVar(value=f"{z:g}")
        self.yaw_speed = tk.StringVar(value=f"{yaw:g}")
        self.avoidance = tuple(tk.StringVar(value="关避障") for _ in STAGES)
        self.avoidance_fields = {key: tk.StringVar() for key, _, _ in FIELDS}
        self.avoidance_snapshot = None
        self.horizontal_step = tk.StringVar(value="0.10")
        self.vertical_step = tk.StringVar(value="0.05")
        self.yaw_step = tk.StringVar(value="5")
        self.summary = tk.StringVar(value="等待 ROS master")
        self.command_status = tk.StringVar()
        self.feedback = tk.StringVar()
        self.record_status = tk.StringVar(value="未启动录制器")
        self.core_status = tk.StringVar(value="等待 Core 状态")
        self.forward_avoidance = tk.StringVar(value="前向避障 · 未在巡航")
        self.flight_status = tk.StringVar()
        self.manual_status = tk.StringVar()
        self.pixel_status = tk.StringVar(value="等待二维地图")
        self.process_status = {key: tk.StringVar(value="未运行") for key in LABELS}
        self.build()
        self.refresh_files()
        self.root.protocol("WM_DELETE_WINDOW", self.close)
        signal.signal(signal.SIGINT, lambda *_: self.close())
        signal.signal(signal.SIGTERM, lambda *_: self.close())
        for target in (self.run_jobs, self.sim.monitor, self.sim.monitor_reloc):
            threading.Thread(target=target, daemon=True).start()
        self.reload_avoidance()
        self.root.after(50, self.update)

    @staticmethod
    def make_output(workspace):
        base = workspace.parent / "outputs/sim_launcher"
        base.mkdir(parents=True, exist_ok=True)
        return Path(tempfile.mkdtemp(dir=base, prefix=strftime("%Y%m%d-%H%M%S-")))

    @staticmethod
    def button(frame, title, command, row, column, **grid):
        button = ttk.Button(frame, text=title, command=command)
        button.grid(row=row, column=column, sticky="ew", padx=3, pady=3, **grid)
        return button

    @staticmethod
    def field(frame, title, variable, row, column, width=11):
        ttk.Label(frame, text=title).grid(row=row, column=column, sticky="w", padx=4)
        entry = ttk.Entry(frame, textvariable=variable, width=width)
        entry.grid(row=row, column=column + 1, sticky="ew", padx=4, pady=3)
        return entry

    def build(self):
        top = ttk.Frame(self.root, padding=(14, 10))
        top.pack(fill="x")
        ttk.Label(top, text="室内无人机仿真", font=("TkDefaultFont", 18, "bold")).pack(anchor="w")
        ttk.Label(top, textvariable=self.summary).pack(anchor="w")
        ttk.Label(top, text=str(self.output)).pack(anchor="w")
        body = ttk.Panedwindow(self.root, orient="horizontal")
        body.pack(fill="both", expand=True, padx=12)
        tabs = ttk.Notebook(body)
        body.add(tabs, weight=3)
        pages = {}
        for key, title in (("simulation", "环境与地图"), ("route", "录制与二维地图"),
                           ("mission", "任务飞行"), ("manual", "手动飞行")):
            pages[key] = ttk.Frame(tabs, padding=10)
            tabs.add(pages[key], text=title)
        self.build_simulation(pages["simulation"])
        self.build_route(pages["route"])
        self.build_mission(pages["mission"])
        self.build_manual(pages["manual"])
        side = ttk.Frame(body, padding=(10, 0, 0, 0))
        body.add(side, weight=2)
        status = ttk.Labelframe(side, text="实时反馈", padding=8)
        status.pack(fill="x", pady=(0, 8))
        ttk.Label(status, textvariable=self.feedback, justify="left", wraplength=390).pack(anchor="w")
        logs = ttk.Labelframe(side, text="运行日志", padding=5)
        logs.pack(fill="both", expand=True)
        self.log_area = ScrolledText(logs, height=17, width=42, wrap="word", state="disabled")
        self.log_area.pack(fill="both", expand=True)
        ttk.Label(self.root, textvariable=self.command_status, padding=(14, 6)).pack(anchor="w")

    def process_row(self, frame, key, row):
        ttk.Label(frame, text=LABELS[key]).grid(row=row, column=0, sticky="w", padx=(3, 12))
        ttk.Label(frame, textvariable=self.process_status[key]).grid(row=row, column=1, sticky="w", padx=3)
        self.button(frame, "启动", lambda: self.start(key), row, 2)
        self.button(frame, "停止", lambda: self.stop(key), row, 3)

    def build_simulation(self, page):
        services = ttk.Labelframe(page, text="仿真进程", padding=8)
        services.pack(fill="x")
        services.columnconfigure(1, weight=1)
        for row, key in enumerate(("master", "world", "mavros", "relay", "mapping", "localize")):
            self.process_row(services, key, row)
        self.button(services, "直接结束仿真", self.end_simulation, 6, 2, columnspan=2)
        ttk.Label(services, text="先启动或连接 ROS Master，再启动仿真、MAVROS 和桥接。").grid(
            row=7, column=0, columnspan=4, sticky="w", pady=4)
        maps = ttk.Labelframe(page, text="三维地图", padding=8)
        maps.pack(fill="x", pady=10)
        maps.columnconfigure(1, weight=1)
        ttk.Label(maps, text="定位用 PCD").grid(row=0, column=0, sticky="w", padx=4)
        self.map_picker = ttk.Combobox(maps, textvariable=self.map, state="readonly", width=24)
        self.map_picker.grid(row=0, column=1, sticky="ew", padx=4)
        self.button(maps, "刷新", self.refresh_files, 0, 2)
        self.field(maps, "新地图名", self.map_output, 1, 0)
        self.button(maps, "保存当前地图", self.save_map, 1, 2)

    def build_route(self, page):
        recorder = ttk.Labelframe(page, text="航点录制与航线选择", padding=8)
        recorder.pack(fill="x")
        recorder.columnconfigure(1, weight=1)
        ttk.Label(recorder, text="已保存航线").grid(row=0, column=0, sticky="w", padx=4)
        self.route_picker = ttk.Combobox(recorder, textvariable=self.route, state="readonly", width=23)
        self.route_picker.grid(row=0, column=1, sticky="ew", padx=4)
        self.button(recorder, "刷新", self.refresh_files, 0, 2)
        self.field(recorder, "新航线名", self.new_route, 1, 0)
        self.button(recorder, "创建录制", lambda: self.start("recorder"), 1, 2)
        self.button(recorder, "停止录制器", lambda: self.stop("recorder"), 1, 3)
        self.field(recorder, "自动间隔（秒）", self.interval, 2, 0)
        self.button(recorder, "自动录制", lambda: self.record("auto_record_start"), 2, 2)
        self.button(recorder, "停止自动录制", lambda: self.record("auto_record_stop"), 2, 3)
        self.button(recorder, "记停留点", lambda: self.record("record"), 3, 1)
        self.button(recorder, "保存航线", lambda: self.record("save"), 3, 2)
        self.button(recorder, "清空内存", self.clear_route, 3, 3)
        self.button(recorder, "标记爬升结束",
                    lambda: self.record("record_transition", RecordWaypointTransitionRequest.START), 4, 1)
        self.button(recorder, "标记车顶巡航结束",
                    lambda: self.record("record_transition", RecordWaypointTransitionRequest.END), 4, 2, columnspan=2)
        ttk.Label(recorder, textvariable=self.record_status, wraplength=470).grid(
            row=5, column=0, columnspan=4, sticky="w", padx=4)
        ttk.Label(recorder, text="手动录制为停留点，自动录制为穿越点。分界点按爬升、车顶巡航的顺序标记。",
                  wraplength=430).grid(row=6, column=0, columnspan=4, sticky="w", padx=4)
        maps = ttk.Labelframe(page, text="二维地图", padding=7)
        maps.pack(fill="both", expand=True, pady=(8, 0))
        maps.columnconfigure(0, weight=1)
        maps.rowconfigure(2, weight=1)
        self.button(maps, "按所选 PCD 和航线生成", self.generate_map, 0, 0)
        ttk.Label(maps, textvariable=self.pixel_status, wraplength=430).grid(row=1, column=0, sticky="w")
        self.canvas = tk.Canvas(maps, background="#f3f4f6", highlightthickness=0, height=170)
        self.canvas.grid(row=2, column=0, sticky="nsew")
        self.canvas.bind("<Configure>", lambda _: self.draw_preview())

    def build_mission(self, page):
        current = ttk.Labelframe(page, text="Core 当前状态", padding=(8, 5))
        current.pack(fill="x", pady=(0, 5))
        current.columnconfigure(0, weight=1)
        ttk.Label(current, textvariable=self.core_status, font=("TkDefaultFont", 13, "bold")).grid(row=0, column=0, sticky="w")
        ttk.Label(current, textvariable=self.forward_avoidance, wraplength=440).grid(row=1, column=0, columnspan=2, sticky="w")
        self.visualization_button = self.button(current, "开启可视化", self.toggle_visualization, 0, 1)

        speed = ttk.Labelframe(page, text="巡航速度上限 · 重启控制入口后生效", padding=8)
        speed.pack(fill="x")
        xy_entry = self.field(speed, "水平（m/s）", self.xy_speed, 0, 0)
        z_entry = self.field(speed, "升降（m/s）", self.z_speed, 0, 2)
        yaw_entry = self.field(speed, "航向角速度（°/s）", self.yaw_speed, 0, 4)
        for entry in (xy_entry, z_entry, yaw_entry):
            entry.bind("<FocusOut>", self.persist_cruise_speeds)
            entry.bind("<Return>", self.persist_cruise_speeds)
        route = ttk.Frame(page)
        route.pack(fill="x", pady=6)
        ttk.Label(route, textvariable=self.map).pack(side="left", padx=4)
        ttk.Label(route, textvariable=self.route).pack(side="left", padx=4)
        for owner, actions in (("core", (("开始任务", "mission"), ("暂停", "pause"), ("继续", "resume"))),
                               ("tracker", (("起飞", "takeoff"), ("执行 / 继续", "start"),
                                            ("暂停", "pause"), ("降落", "land")))):
            group = ttk.Labelframe(page, text=LABELS[owner], padding=8)
            group.pack(fill="x", pady=5)
            group.columnconfigure(1, weight=1)
            self.process_row(group, owner, 0)
            for col, (label, action) in enumerate(actions):
                button = self.button(group, label, lambda owner=owner, action=action: self.fly(owner, action), 1, col)
                if owner == "core" and action == "resume":
                    self.resume_button = button
            if owner == "core":
                self.return_button = self.button(group, "返航", lambda: self.fly("core", "return"), 1, 3)
                self.return_button.state(["disabled"])
                self.button(group, "结束巡检", self.end_core, 2, 2, columnspan=2)
                for row, (title, variable) in enumerate(zip(("起飞阶段", "巡航阶段", "降落阶段"), self.avoidance), 2):
                    ttk.Label(group, text=title).grid(row=row, column=0, sticky="w", padx=4)
                    choices = tuple(AVOIDANCE_LABELS) if row < 4 else ("关避障", "只悬停")
                    ttk.Combobox(group, textvariable=variable, values=choices, state="readonly", width=11).grid(
                        row=row, column=1, sticky="ew", padx=3, pady=2)
                settings = ttk.Frame(group)
                settings.grid(row=5, column=0, columnspan=4, sticky="ew")
                for index, (key, title, _) in enumerate(FIELDS):
                    self.field(settings, title, self.avoidance_fields[key], index // 2, (index % 2) * 2, width=7)
                self.button(group, "重新读取", self.reload_avoidance, 6, 0, columnspan=2)
                self.button(group, "保存到避障配置", self.save_avoidance, 6, 2, columnspan=2)
                ttk.Label(group, text="当前输入用于下一次仿真。保存会更新实机共用配置。避障绕行目前按关闭执行。",
                          wraplength=430).grid(row=7, column=0, columnspan=4, sticky="w", padx=4, pady=(3, 0))
        ttk.Label(page, textvariable=self.flight_status, wraplength=450).pack(anchor="w", pady=7)
        ttk.Label(page, text="Core 执行模拟媒体动作，并在末停留点降落。", wraplength=450).pack(anchor="w")

    def build_manual(self, page):
        commands = ttk.Labelframe(page, text="手动控制器", padding=8)
        commands.pack(fill="x")
        commands.columnconfigure(1, weight=1)
        self.process_row(commands, "manual", 0)
        self.button(commands, "起飞", lambda: self.fly("manual", "takeoff"), 1, 0)
        self.button(commands, "降落", lambda: self.fly("manual", "land"), 1, 1)
        self.button(commands, "启用点按", lambda: self.manual(True), 1, 2)
        self.button(commands, "退出点按", lambda: self.manual(False), 1, 3)
        control = ttk.Labelframe(page, text="每次点按累加速度", padding=8)
        control.pack(fill="x", pady=8)
        for row, (title, value) in enumerate((("水平步长（m/s）", self.horizontal_step),
                                              ("升降步长（m/s）", self.vertical_step),
                                              ("转向步长（°/s）", self.yaw_step))):
            self.field(control, title, value, row, 0)
        for axis, (positive, negative) in enumerate((("前", "后"), ("左", "右"),
                                                     ("上升", "下降"), ("左转", "右转"))):
            for sign, text in ((1, positive), (-1, negative)):
                self.button(control, text, lambda axis=axis, sign=sign: self.adjust(axis, sign),
                            3 + axis // 2, (axis % 2) * 2 + int(sign < 0))
        self.button(control, "归零悬停", self.hover, 5, 0, columnspan=4)
        ttk.Label(page, textvariable=self.manual_status, wraplength=460).pack(anchor="w", pady=6)
        ttk.Label(page, text="先启动建图或定位。QGC 可接管 PX4。", wraplength=460).pack(anchor="w")

    def refresh_files(self):
        for directory, suffix, widget, variable in (
            (self.sim.maps, ".pcd", self.map_picker, self.map),
            (self.sim.routes, ".yaml", self.route_picker, self.route),
        ):
            names = sorted(path.name for path in directory.glob("*" + suffix)
                           if path.is_file() and not path.is_symlink() and not path.name.startswith("."))
            widget["values"] = names
            if names and variable.get() not in names:
                variable.set(names[0])

    def submit(self, label, work, success=None):
        if self.busy:
            self.command_status.set("上一项操作仍在执行")
            return
        self.busy = True
        self.command_status.set(f"{label}…")
        self.jobs.put((label, work, success))

    def run_jobs(self):
        while not self.sim.finished.is_set():
            label, work, success = self.jobs.get()
            try:
                result = work()
                self.messages.put(("result", label, success, result))
            except Exception as error:
                self.sim.log(f"{label}失败 · {error}")
                self.messages.put(("error", str(error)))

    def persist_cruise_speeds(self, _event=None):
        try:
            save_cruise_speeds(self.speed_preferences, self.xy_speed.get(), self.z_speed.get(), self.yaw_speed.get())
        except OSError as error:
            self.sim.log(f"保存巡航速度失败 · {error}")

    def toggle_visualization(self):
        if self.sim.owned("visualization"):
            self.submit("关闭可视化", lambda: self.sim.stop("visualization"))
        else:
            self.submit("开启可视化", lambda: self.sim.start("visualization"))

    def start(self, key):
        if key in ("core", "tracker"):
            self.persist_cruise_speeds()
        options = dict(map_name=self.map.get(), route_name=self.route.get(),
                       xy=self.xy_speed.get(), z=self.z_speed.get(), yaw=self.yaw_speed.get(),
                       interval=self.interval.get())
        if key == "recorder":
            options["route_name"] = self.new_route.get()
        if key == "core":
            if self.avoidance_snapshot is None:
                self.command_status.set("请先读取避障配置")
                return
            options["avoidance_settings"] = self.avoidance_values()
        self.submit(f"启动 {LABELS[key]}", lambda: self.sim.start(key, **options))

    def avoidance_values(self):
        values = {key: field.get() for key, field in self.avoidance_fields.items()}
        values[MODE_KEY] = {stage: AVOIDANCE_LABELS[field.get()] for stage, field in zip(STAGES, self.avoidance)}
        return values

    def show_avoidance(self, result):
        settings, self.avoidance_snapshot = result
        for stage, field in zip(STAGES, self.avoidance):
            field.set(AVOIDANCE_NAMES[settings[MODE_KEY][stage]])
        for key, field in self.avoidance_fields.items():
            field.set(str(settings[key]))

    def reload_avoidance(self):
        self.submit("读取避障配置", self.sim.load_avoidance, self.show_avoidance)

    def save_avoidance(self):
        snapshot = self.avoidance_snapshot
        if snapshot is None:
            self.command_status.set("请先读取避障配置")
            return
        if not messagebox.askyesno("保存共用避障配置", "保存会写回避障包配置，影响后续读取该文件的实机任务。确定保存？"):
            return
        values = self.avoidance_values()
        self.submit("保存共用避障配置", lambda: self.sim.save_avoidance(values, snapshot), self.show_avoidance)

    def stop(self, key):
        if key == "manual":
            self.manual(False)
        self.submit(f"停止 {LABELS[key]}", lambda: self.sim.stop(key))

    def end_core(self):
        self.submit("结束 Core 巡检", self.sim.end_core)

    def end_simulation(self):
        if messagebox.askyesno("直接结束仿真", "立即停止本窗口的 Gazebo、PX4 SITL 和相关仿真进程？"):
            self.manual(False)
            self.submit("直接结束仿真", self.sim.end_simulation)

    def fly(self, owner, action):
        if owner == "manual" and action == "land":
            self.manual(False)
        if action in ("takeoff", "mission") and not messagebox.askyesno(
                "确认仿真飞行", f"确认向 {LABELS[owner]}发送飞行请求？"):
            return
        self.submit(f"{LABELS[owner]} · {action}", lambda: self.sim.flight_action(owner, action))

    def save_map(self):
        name = self.map_output.get()
        def saved(name):
            self.refresh_files()
            self.map.set(name)
        self.submit("保存三维地图", lambda: self.sim.save_map(name), saved)

    def record(self, action, transition=None):
        def saved(_):
            self.refresh_files()
            self.route.set(self.sim.recorder_path.name)
        self.submit("航点录制", lambda: self.sim.record(action, transition), saved if action == "save" else None)

    def clear_route(self):
        if messagebox.askyesno("清空内存", "清空当前内存航点？已经保存的 YAML 会保留。"):
            self.record("clear")

    def generate_map(self):
        map_name, route_name = self.map.get(), self.route.get()
        try:
            pcd = self.sim.selected(self.sim.maps, map_name, ".pcd")
            route = self.sim.selected(self.sim.routes, route_name, ".yaml")
        except (ValueError, RuntimeError) as error:
            self.command_status.set(str(error))
            return
        existing = [str(path) for path in map_products(route, self.sim.map2d, self.sim.waypoint_pixels) if path.exists()]
        if existing and not messagebox.askyesno("更新生成文件", "替换以下已有文件？\n" + "\n".join(existing)):
            return

        def generate():
            return convert_map(pcd, route, self.sim.paths["localize"] / "scripts", self.output,
                               self.sim.map2d, self.sim.waypoint_pixels, overwrite=bool(existing))

        def generated(result):
            image, pixels, transform = result
            self.projection = image, transform, map_name, route_name
            self.preview_size = None
            self.draw_preview()
            self.sim.log(f"二维地图已保存 · {image}")
            self.sim.log(f"航点像素坐标已保存 · {pixels}")
        self.submit("生成二维地图", generate, generated)

    def draw_preview(self):
        if self.projection is None:
            return
        width, height = self.canvas.winfo_width(), self.canvas.winfo_height()
        if min(width, height) < 10 or self.preview_size == (width, height):
            return
        with Image.open(self.projection[0]) as image:
            self.image_dimensions = image.size
            image.thumbnail((width, height))
            self.preview = ImageTk.PhotoImage(image)
        self.preview_size = width, height
        self.canvas.delete("all")
        self.canvas.create_image(0, 0, anchor="nw", image=self.preview)

    def update_projection(self, graph, pose):
        if self.projection is None:
            return
        _, transform, map_name, route_name = self.projection
        self.canvas.delete("pixel")
        if pose is None or graph.map_name != map_name:
            self.pixel_status.set(f"{map_name} · {route_name} · 等待该地图的新鲜定位")
            return
        px, py = self.world_to_pixel(pose.position.x, pose.position.y, *transform)
        self.pixel_status.set(f"{map_name} · {route_name} · 当前像素 ({px:.1f}, {py:.1f})")
        if self.preview is not None and 0 <= px < self.image_dimensions[0] and 0 <= py < self.image_dimensions[1]:
            x = px * self.preview.width() / self.image_dimensions[0]
            y = py * self.preview.height() / self.image_dimensions[1]
            self.canvas.create_oval(x - 4, y - 4, x + 4, y + 4, fill="#d33636", outline="white", tags="pixel")

    def manual(self, enabled):
        try:
            self.sim.set_manual(enabled)
        except RuntimeError as error:
            self.command_status.set(str(error))

    def hover(self):
        self.manual(self.sim.manual_enabled)

    def adjust(self, axis, sign):
        try:
            if axis < 2:
                step = bounded(self.horizontal_step.get(), "水平步长", 0.01, 0.5)
            elif axis == 2:
                step = bounded(self.vertical_step.get(), "升降步长", 0.01, 0.25)
            else:
                step = math.radians(bounded(self.yaw_step.get(), "转向步长", 1, 35))
            self.sim.adjust(axis, sign, step)
        except (ValueError, RuntimeError) as error:
            self.command_status.set(str(error))

    def close(self):
        self.persist_cruise_speeds()
        self.manual(False)
        self.submit("关闭仿真启动器", self.sim.close, lambda _: self.root.destroy())

    def update_core_status(self, graph, core):
        return_paused = self.sim.core_return_paused(core)
        returning = core is not None and core.data == "Return"
        if core is None:
            if not graph.online:
                status = "ROS Master 未连接"
            elif self.sim.active("core", graph):
                status = "等待 Core 状态"
            elif self.sim.owned("core_controller"):
                status = "巡检已结束 · 仿真控制器保留"
            else:
                status = "Core 未启动"
        else:
            state = core.data
            status = "返航暂停（Paused）" if return_paused else f"{CORE_STATES.get(state, '未知状态')}（{state}）"
            if state in ("Cruise", "Return"):
                stage = self.sim.core_cruise_stage(graph)
                status += f" · {CRUISE_STAGES.get(stage, '航段未报告')}"
        self.core_status.set(status)
        avoidance = self.sim.forward_avoidance_status(graph, core)
        label = "返航避障" if returning or return_paused else "前向避障"
        self.forward_avoidance.set(f"{label} · {avoidance}")
        can_return = core is not None and core.data == "Paused" and self.sim.owned("core")
        self.resume_button.state(["disabled"] if return_paused else ["!disabled"])
        self.return_button.configure(text="继续返航" if return_paused else "返航")
        self.return_button.state(["!disabled"] if can_return else ["disabled"])

    def update_status(self):
        graph = self.sim.graph
        master = "本窗口启动" if self.sim.owned("master") else "外部 master"
        self.summary.set(f"{self.sim.master} · {master if graph.online else '未连接'}")
        for key, label in self.process_status.items():
            if self.sim.owned(key):
                status = "本窗口启动"
                if key == "world" and not graph.online:
                    status += " · ROS 未连接"
            else:
                status = "外部运行" if self.sim.active(key, graph) else "未运行"
            label.set(status)
        caption = "关闭可视化" if self.sim.owned("visualization") else "开启可视化"
        if self.visualization_button.cget("text") != caption:
            self.visualization_button.configure(text=caption)
        px4 = self.sim.sample("state", 3.0, 3.0)
        extended = self.sim.sample("extended", 3.0, 3.0)
        core = self.sim.core_state(graph)
        tracker = self.sim.sample("tracker", None, 3.0)
        map_pose = self.sim.pose("map_odom")
        local_pose = self.sim.pose("local_odom")
        reloc = {None: "等待", True: "成功", False: "未通过"}[self.sim.reloc]
        def position(pose):
            if pose is None:
                return "等待新鲜数据"
            pos = pose.position
            return f"({pos.x:.2f}, {pos.y:.2f}, {pos.z:.2f}) m"
        self.feedback.set("\n".join((
            f"PX4  {px4.mode} · {'已解锁' if px4.armed else '已上锁'}" if px4 and px4.connected else "PX4  等待新鲜连接反馈",
            f"着地状态  { {1: '已着地', 2: '在空中', 3: '起飞', 4: '降落'}.get(extended.landed_state, '未知') }"
            if extended else "着地状态  等待反馈",
            f"定位 PCD  {graph.map_name or '等待定位'}",
            f"/slam_reloc_check  {reloc}",
            f"/Odometry_global  {position(map_pose)}",
            f"/Odometry  {position(local_pose)}",
        )))
        self.update_core_status(graph, core)
        flight = [f"跟踪  {tracker.data if tracker else '等待'}"]
        for key in ("core", "tracker"):
            if self.sim.owned(key) and key in self.sim.control_paths:
                pcd, route, xy, z = self.sim.control_paths[key]
                flight.append(f"{LABELS[key]}已加载 {pcd} / {route} · 限速 {xy:.2f}/{z:.2f} m/s")
        self.flight_status.set("\n".join(flight))
        recorder = self.sim.recorder_path
        record_mode = "自动录制中" if self.sim.recorder_auto else "已启动"
        self.record_status.set(f"{recorder.name} · {record_mode}" if self.sim.owned("recorder") else "未启动录制器")
        x, y, z, yaw = self.sim.velocity
        status = "已启用" if self.sim.manual_enabled else "等待启用"
        self.manual_status.set(f"{status} · 前后 {x:+.2f} · 左右 {y:+.2f} · 升降 {z:+.2f} m/s · 转向 {math.degrees(yaw):+.0f} °/s")
        self.update_projection(graph, map_pose)

    def update(self):
        try:
            self.sim.manual_tick()
            for _ in range(180):
                try:
                    message = self.messages.get_nowait()
                except queue.Empty:
                    break
                kind, *values = message
                if kind == "log":
                    self.log_area.configure(state="normal")
                    self.log_area.insert("end", values[0] + "\n")
                    if int(self.log_area.index("end-1c").split(".")[0]) > 900:
                        self.log_area.delete("1.0", "100.0")
                    self.log_area.see("end")
                    self.log_area.configure(state="disabled")
                elif kind == "error":
                    self.busy = False
                    self.command_status.set(values[0])
                else:
                    self.busy = False
                    label, callback, result = values
                    self.command_status.set(f"{label}完成")
                    if callback is not None:
                        callback(result)
                    if self.sim.finished.is_set():
                        return
            self.update_status()
        finally:
            if not self.sim.finished.is_set():
                self.root.after(50, self.update)


def main():
    default_workspace = Path(__file__).resolve().parents[3]
    if not (default_workspace / "src/indooruav_simulate").exists():
        default_workspace = Path.home() / "Project/IndoorUavInspection2/catkin_ws"
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--workspace", type=Path, default=default_workspace)
    parser.add_argument("--px4", type=Path, default=Path.home() / "PX4_Firmware")
    parser.add_argument("--driver-workspace", type=Path, default=Path.home() / "Project/MID360/catkin_ws")
    args = parser.parse_args()
    for name in ("workspace", "px4", "driver_workspace"):
        setattr(args, name, getattr(args, name).expanduser().resolve())
    root = tk.Tk()
    try:
        Launcher(root, args)
    except (RuntimeError, OSError, ValueError) as error:
        messagebox.showerror("仿真启动器", str(error))
        return 1
    root.mainloop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
