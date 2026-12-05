"""瑞萨板真实数据实时显示，串口线程收发及维持心跳，Tk 主线程更新地图。"""
import csv
from datetime import datetime
import math
import queue
import struct
import threading
import time
from pathlib import Path
import tkinter as tk
from tkinter import ttk, messagebox
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure
from matplotlib.patches import Rectangle
from matplotlib.collections import PatchCollection
import numpy as np
from simulation import Grid, defaults

BOARD_MAP_SPAN = 18.0
MAP_VIEW_LIMITS = (-BOARD_MAP_SPAN / 2, BOARD_MAP_SPAN / 2)
BOARD_MAP_RESOLUTION = 0.04
BOARD_SNAPSHOT_SIZE = 225
SLAM_DIAGNOSTIC = struct.Struct('<2sBBIQIII8f')
SLAM_MATCH_TRACE = struct.Struct('<8fBBHB3x')
SLAM_TRACE_PAYLOAD = SLAM_DIAGNOSTIC.size + SLAM_MATCH_TRACE.size
SLAM_MATCH_STAGES = ('tracking', 'near_search', 'near_confirm', 'sector_search',
                     'wide_search', 'wide_confirm', 'expanded_tracking')
SLAM_MATCH_DECISIONS = (
    'none', 'accepted', 'bootstrap', 'no_candidate', 'degenerate', 'score_too_low', 'hit_ratio_too_low',
    'position_outside_window', 'yaw_outside_window', 'insufficient_gain_over_prior', 'cell_not_observed_free',
    'insufficient_ray_consistency', 'confirmation_position_mismatch', 'confirmation_yaw_mismatch',
    'awaiting_confirmation', 'sector_candidate', 'ambiguous_sectors', 'stop_required',
)
SNAPSHOT_DIAGNOSTIC = struct.Struct('<IQII')
BOARD_SNAPSHOT_PAYLOAD = 19 + (BOARD_SNAPSHOT_SIZE**2 + 3) // 4 + SNAPSHOT_DIAGNOSTIC.size
# Snapshot payload length -> (grid width, span in meters by protocol version).
SNAPSHOT_LAYOUTS = {
    2519: (100, {3: 6.0}),
    22519: (300, {4: 6.0, 5: 12.0, 6: 24.0}),
    3926: (125, {7: 10.0}),
    7676: (175, {8: 14.0}),
    7696: (175, {9: 14.0}),
    BOARD_SNAPSHOT_PAYLOAD: (BOARD_SNAPSHOT_SIZE, {10: BOARD_MAP_SPAN}),
}


def _crc_entry(value):
    for _ in range(8): value = (value >> 1) ^ (0xa001 if value & 1 else 0)
    return value


_CRC_TABLE = tuple(_crc_entry(i) for i in range(256))


def crc16(data):
    crc = 0xffff
    for b in data: crc = (crc >> 8) ^ _CRC_TABLE[(crc ^ b) & 255]
    return crc


def map_rays(rays, reverse):
    """Convert the board's ray angles for the selected PC-side convention."""
    return [(-angle if reverse else angle, distance, hit)
            for angle, distance, hit in rays]


def relative_pose(pose, origin):
    """Translate odometry into a fixed frame anchored at the first received pose."""
    return (pose[0] - origin[0], pose[1] - origin[1], pose[2])


def real_map_settings():
    settings = defaults()['map']
    size = round(BOARD_MAP_SPAN / BOARD_MAP_RESOLUTION)
    settings.update(width=size, height=size, resolution=BOARD_MAP_RESOLUTION,
                    origin_x=MAP_VIEW_LIMITS[0], origin_y=MAP_VIEW_LIMITS[0])
    return settings


def obstacle_boxes(occupied, min_cells=1):
    """8-connected boxes, merging row runs instead of visiting every pixel."""
    occupied = np.asarray(occupied, dtype=bool)
    edges = np.diff(np.pad(occupied.astype(np.int8), ((0, 0), (1, 1))), axis=1)
    parents = []; bounds = []; counts = []; previous = []
    def root(i):
        while parents[i] != i:
            parents[i] = parents[parents[i]]; i = parents[i]
        return i
    for y, row in enumerate(edges):
        starts = np.flatnonzero(row == 1); ends = np.flatnonzero(row == -1)
        current = []; first = 0
        for x0, x1 in zip(starts.tolist(), ends.tolist()):
            label = len(parents); parents.append(label)
            bounds.append([x0, y, x1, y+1]); counts.append(x1-x0)
            while first < len(previous) and previous[first][1] < x0: first += 1
            k = first
            while k < len(previous) and previous[k][0] <= x1:
                other = root(previous[k][2]); label = root(label)
                if label != other:
                    lo, hi = min(label, other), max(label, other)
                    parents[hi] = lo
                    a, b = bounds[lo], bounds[hi]
                    bounds[lo] = [min(a[0], b[0]), min(a[1], b[1]), max(a[2], b[2]), max(a[3], b[3])]
                    counts[lo] += counts[hi]; label = lo
                k += 1
            current.append((x0, x1, label))
        previous = current
    return [tuple(box) for i, box in enumerate(bounds) if parents[i] == i and counts[i] >= min_cells]


NAV_PLAN, NAV_PATH_RECEIVED, NAV_GET_PATH = 8, 9, 10
NAV_PLANNING, NAV_READY, NAV_RUNNING, NAV_RECOVERING, NAV_PREVIEW = 1, 2, 3, 7, 8
MAX_PATH_POINTS = 1500


def navigation_command(command, sequence, goal=None):
    """编码导航命令。规划请求附带地图上的米制终点。"""
    coordinates = struct.pack('<ff', *goal) if goal is not None else b''
    body = struct.pack('<HBBBB', 4 + len(coordinates), ord('N'), 1, command, sequence) + coordinates
    return b'\xa5\x5a' + body + struct.pack('<H', crc16(body))


NAV_STATES = ('手动建图', 'NavFn 规划中', '路线就绪，按手柄 START 发车', '自动运行', '已停止',
              '已到达终点', '错误', '自主恢复中', '等待路径预览')
NAV_ERRORS = ('正常', '当前状态不允许此操作', '等待有效地图位姿', '路径或搜索工作区容量不足',
              '等待通信恢复', '起终点或路径受到障碍物阻挡', '小车已偏离预览起点',
              '底盘通信异常', '车体或目标接近地图边界', '未找到通往终点的路线', '规划失败',
              '底盘里程计缺失或超时（150 ms）', '等待足够的里程计样本估算速度', '制动中，等待车身停稳',
              '等待新的雷达观测', '定位未确认，正在自主重定位', '低位移持续转向，停车重规划',
              '激光短时失配，低速跟踪或局部绕行')


class StreamParser:
    def __init__(self):
        self.buf = bytearray()
        self.bad = 0

    def feed(self, data):
        self.buf.extend(data)
        result = []
        while len(self.buf) >= 4:
            if self.buf[:2] != b'\xa5\x5a':
                del self.buf[0]
                continue
            length = int.from_bytes(self.buf[2:4], 'little')
            path_length = 14 <= length <= 6 + 8 * MAX_PATH_POINTS and (length - 6) % 8 == 0
            snapshot_layout = SNAPSHOT_LAYOUTS.get(length)
            is_diagnostic = length in (SLAM_DIAGNOSTIC.size, SLAM_TRACE_PAYLOAD)
            if not path_length and snapshot_layout is None and length != 10 and not is_diagnostic and (
                length < 17 or length > 145 or (length - 17) % 8
            ):
                self.bad += 1; del self.buf[0]; continue
            total = length + 6
            is_path = False
            if path_length:
                # A v7 snapshot and a 490-point path have the same payload length.
                if len(self.buf) < 6: break
                is_path = self.buf[4:6] == b'P\x01'
                if not is_path and (snapshot_layout is None or self.buf[4] != ord('M')):
                    self.bad += 1; del self.buf[0]; continue
            if len(self.buf) < total: break
            frame = self.buf[:total]
            if crc16(frame[2:-2]) != int.from_bytes(frame[-2:], 'little'):
                self.bad += 1; del self.buf[0]; continue
            if is_diagnostic:
                tag, event, flags, event_id, board_us, scan_id, revision, snapshot_id, *values = \
                    SLAM_DIAGNOSTIC.unpack_from(frame, 4)
                has_trace = length == SLAM_TRACE_PAYLOAD
                if has_trace and tag == b'D\x02' and event == 1:
                    trace = SLAM_MATCH_TRACE.unpack_from(frame, 4 + SLAM_DIAGNOSTIC.size)
                    result.append(('slam_diagnostic', event, flags, event_id, board_us,
                                   scan_id, revision, snapshot_id, *values, *trace))
                elif has_trace or tag != b'D\x01' or event not in (1, 2):
                    self.bad += 1
                else:
                    result.append(('slam_diagnostic', event, flags, event_id, board_us,
                                   scan_id, revision, snapshot_id, *values))
                del self.buf[:total]; continue
            if is_path:
                count = (length - 6) // 8
                points = tuple(struct.iter_unpack('<ff', frame[10:-2]))
                if frame[7] != 0 or int.from_bytes(frame[8:10], 'little') != count or any(
                    not math.isfinite(x) or not math.isfinite(y) for x, y in points
                ):
                    self.bad += 1
                else:
                    result.append(('path', frame[6], points))
                del self.buf[:total]; continue
            if length == 10:
                if frame[4:6] != b'N\x01':
                    self.bad += 1; del self.buf[:total]; continue
                result.append(('navigation', *struct.unpack_from('<BBBBHH', frame, 6)))
                del self.buf[:total]; continue
            if snapshot_layout is not None:
                size, spans = snapshot_layout
                if frame[4] != ord('M') or frame[5] not in spans or frame[22] > 1:
                    self.bad += 1; del self.buf[:total]; continue
                seq, x, y, yaw = struct.unpack_from('<Ifff', frame, 6)
                if not all(math.isfinite(v) for v in (x, y, yaw)):
                    self.bad += 1; del self.buf[:total]; continue
                packed = np.frombuffer(frame, dtype=np.uint8, count=(size * size + 3) // 4, offset=23)
                unpacked = (packed[:, None] >> np.array([0, 2, 4, 6], dtype=np.uint8)) & 3
                cells = unpacked.ravel()[:size * size].reshape(size, size)
                snapshot = ('map', seq, (x, y, yaw) if frame[22] else None, cells, spans[frame[5]])
                if frame[5] >= 9:
                    metadata = SNAPSHOT_DIAGNOSTIC.unpack_from(frame, 23 + packed.size)
                    snapshot += (metadata,)
                result.append(snapshot)
                del self.buf[:total]; continue
            seq, x, y, yaw, count = struct.unpack_from('<IfffB', frame, 4)
            if count > 16 or length != 17 + 8 * count:
                self.bad += 1; del self.buf[0]; continue
            rays = [(*struct.unpack_from('<ff', frame, 21 + 8*i), 1) for i in range(count)]
            if not all(math.isfinite(v) for v in (x, y, yaw)) or any(not math.isfinite(a) or not math.isfinite(d) or d <= 0 for a, d, _ in rays):
                self.bad += 1; del self.buf[:total]; continue
            result.append((seq, (x, y, yaw), rays))
            del self.buf[:total]
        return result


class SlamDiagnosticLog:
    fields = (
        'event', 'board_us', 'pc_receive_unix_ns', 'event_id', 'scan_id', 'snapshot_id',
        'map_revision', 'diagnostic_dropped_total', 'mapping', 'match_result',
        'match_valid', 'match_degenerate', 'score', 'hit_ratio',
        'before_x_m', 'before_y_m', 'before_yaw_rad', 'after_x_m', 'after_y_m', 'after_yaw_rad',
        'occupied_added', 'occupied_removed',
        'navigation_state', 'navigation_error', 'navigation_path_points', 'navigation_target_index',
        'navigation_sequence',
        'candidate_x_m', 'candidate_y_m', 'candidate_yaw_rad', 'match_stage', 'match_decision',
        'prior_score', 'prior_hit_ratio', 'ray_score', 'sweep_slot', 'sweep_decision',
        'sweep_best_score', 'sweep_alternate_score',
    )

    def __init__(self, path):
        self.stream = path.open('x', encoding='utf-8', newline='', buffering=1)
        self.writer = csv.DictWriter(self.stream, self.fields)
        self.previous_occupied = None
        self.previous_navigation = None
        self.previous_navigation_ns = 0
        self.previous_path = None
        try:
            self.writer.writeheader()
        except OSError:
            self.stream.close()
            raise

    def record(self, frame):
        received_ns = time.time_ns()
        if frame[0] == 'slam_diagnostic':
            (_, event, flags, event_id, board_us, scan_id, revision, snapshot_id,
             before_x, before_y, before_yaw, after_x, after_y, after_yaw, score, hit_ratio, *trace) = frame
            row = dict(event='match' if event == 1 else 'loop_commit', board_us=board_us,
                       event_id=event_id, scan_id=scan_id, map_revision=revision,
                       snapshot_id=snapshot_id, mapping=int(bool(flags & 16)), score=score, hit_ratio=hit_ratio,
                       before_x_m=before_x, before_y_m=before_y, before_yaw_rad=before_yaw,
                       after_x_m=after_x, after_y_m=after_y, after_yaw_rad=after_yaw)
            if event == 1:
                row['match_result'] = 'bootstrap' if flags & 1 else ('accepted' if flags & 8 else 'fallback')
                row['match_valid'] = int(bool(flags & 2))
                row['match_degenerate'] = int(bool(flags & 4))
            if trace:
                (x, y, yaw, prior_score, prior_hit, ray_score, best_score, alternate_score,
                 stage, decision, slot, sweep_decision) = trace
                row['match_stage'] = SLAM_MATCH_STAGES[stage] if stage < len(SLAM_MATCH_STAGES) else stage
                row['match_decision'] = (SLAM_MATCH_DECISIONS[decision]
                                         if decision < len(SLAM_MATCH_DECISIONS) else decision)
                if decision not in (2, 3):  # Bootstrap and no matcher output have no candidate pose.
                    row.update(candidate_x_m=x, candidate_y_m=y, candidate_yaw_rad=yaw)
                if slot != 0xffff:
                    row['sweep_slot'] = slot
                if sweep_decision:
                    row['sweep_decision'] = (SLAM_MATCH_DECISIONS[sweep_decision]
                                             if sweep_decision < len(SLAM_MATCH_DECISIONS) else sweep_decision)
                metrics = dict(prior_score=prior_score, prior_hit_ratio=prior_hit, ray_score=ray_score,
                               sweep_best_score=best_score, sweep_alternate_score=alternate_score)
                row.update({key: value for key, value in metrics.items() if math.isfinite(value)})
        elif frame[0] == 'map' and len(frame) == 6:
            _, scan_id, pose, cells, _, metadata = frame
            snapshot_id, board_us, revision, dropped = metadata
            row = dict(event='snapshot', board_us=board_us, scan_id=scan_id,
                       snapshot_id=snapshot_id, map_revision=revision, diagnostic_dropped_total=dropped)
            if pose is not None:
                row.update(after_x_m=pose[0], after_y_m=pose[1], after_yaw_rad=pose[2])
            occupied = cells >= 2
            if self.previous_occupied is not None:
                row['occupied_added'] = np.count_nonzero(occupied & ~self.previous_occupied)
                row['occupied_removed'] = np.count_nonzero(~occupied & self.previous_occupied)
            self.previous_occupied = occupied
        elif frame[0] == 'path':
            _, sequence, points = frame
            if not points or frame == self.previous_path:
                return
            self.previous_path = frame
            row = dict(event='path', navigation_sequence=sequence, navigation_path_points=len(points),
                       before_x_m=points[0][0], before_y_m=points[0][1],
                       after_x_m=points[-1][0], after_y_m=points[-1][1])
        elif frame[0] == 'navigation':
            _, _, sequence, state, error, count, target = frame
            status = (sequence, state, error, count)
            if status == self.previous_navigation and received_ns - self.previous_navigation_ns < 1_000_000_000:
                return
            row = dict(event='navigation', navigation_sequence=sequence, navigation_state=state, navigation_error=error,
                       navigation_path_points=count, navigation_target_index=target)
            self.previous_navigation = status
            self.previous_navigation_ns = received_ns
        else:
            return
        row['pc_receive_unix_ns'] = received_ns
        self.writer.writerow(row)

    def close(self):
        self.stream.close()


class RealMappingWindow:
    def __init__(self, parent, library):
        self.win = tk.Toplevel(parent); self.win.title('真实数据实时建图'); self.win.geometry('850x800')
        self.win.protocol('WM_DELETE_WINDOW', self.close)
        self.lib = Path(library).with_name('libmapreal.dll' if Path(library).suffix == '.dll' else 'libmapreal.so')
        self.write_lock = threading.Lock(); self.map_lock = threading.Lock(); self.latest_map = None
        self.grid = None; self.device = None; self.worker = None; self.stop = threading.Event()
        self.queue = queue.Queue(maxsize=64); self.parser = StreamParser(); self.last = None; self.gaps = 0; self.count = 0; self.synced = False
        top = ttk.Frame(self.win); top.pack(fill='x', padx=8, pady=6)
        ttk.Label(top, text='串口').pack(side='left'); self.port = tk.StringVar()
        self.ports = ttk.Combobox(top, textvariable=self.port, width=12); self.ports.pack(side='left', padx=4)
        ttk.Button(top, text='刷新', command=self.refresh).pack(side='left')
        ttk.Button(top, text='连接', command=self.connect).pack(side='left', padx=4)
        ttk.Button(top, text='断开', command=self.disconnect).pack(side='left')
        ttk.Label(top, text='显示板端地图快照').pack(side='left', padx=8)
        navigation_bar = ttk.Frame(self.win); navigation_bar.pack(fill='x', padx=8, pady=4)
        ttk.Label(navigation_bar, text='建图后左键点选地图终点，按一次手柄 START 发车').pack(side='left', padx=6)
        ttk.Button(navigation_bar, text='Stop（急停）', command=lambda: self.send_navigation(4)).pack(side='left')
        ttk.Button(navigation_bar, text='手动控制', command=lambda: self.send_navigation(6)).pack(side='left', padx=6)
        self.nav_status = tk.StringVar(value='导航：等待连接。')
        ttk.Label(self.win, textvariable=self.nav_status).pack(fill='x', padx=8)
        self.nav_sequence = 0; self.last_nav_received = 0; self.last_map_received = 0
        self.connected_at = 0
        self.last_nav_summary = ''
        self.pending_navigation = None
        self.nav_state = 0
        self.requested_plan = None
        self.latest_path = None
        self.map_pose = None
        serial_options = ttk.Frame(self.win); serial_options.pack(fill='x', padx=8)
        ttk.Label(serial_options, text='波特率').pack(side='left')
        self.baud = tk.StringVar(value='9600')
        self.baud_select = ttk.Combobox(serial_options, textvariable=self.baud, width=12,
                                        values=('9600', '19200', '38400', '57600', '115200', '230400', '460800', '921600'))
        self.baud_select.pack(side='left', padx=4)
        ttk.Label(serial_options, text='8N1（可输入其他波特率；连接后修改需重新连接）').pack(side='left')
        view_min, view_max = MAP_VIEW_LIMITS
        self.status = tk.StringVar(value=f'连接后等待板端地图快照，显示范围 {view_min:+g} 至 {view_max:+g} 米。')
        ttk.Label(self.win, textvariable=self.status).pack(fill='x', padx=8)
        self.log_status = tk.StringVar(value='连接后自动保存建图诊断 CSV。')
        ttk.Label(self.win, textvariable=self.log_status).pack(fill='x', padx=8)
        self.fig = Figure(figsize=(7, 7)); self.fig.subplots_adjust(left=.12, right=.95, bottom=.12, top=.95); self.ax = self.fig.add_subplot(111)
        self.canvas = FigureCanvasTkAgg(self.fig, self.win); self.canvas.get_tk_widget().pack(fill='both', expand=True)
        self.refresh(); self.clear(); self.win.after(100, self.tick)
        self.path_line, = self.ax.plot([], [], color='#00a5ed', linewidth=2, zorder=4)
        self.goal_dot, = self.ax.plot([], [], 'o', color='#00a5ed', markersize=6, zorder=4)
        self.canvas.mpl_connect('button_press_event', self.select_goal)

    def select_goal(self, event):
        """仅在有板端地图和位姿时，把鼠标坐标作为米制终点发送。"""
        if event.inaxes is not self.ax or event.button != 1 or event.xdata is None or event.ydata is None:
            return
        if not self.device or self.map_pose is None:
            self.nav_status.set('导航：请先连接并等待板端地图和位姿。')
            return
        if (self.nav_state >= len(NAV_STATES) or
                self.nav_state in (NAV_PLANNING, NAV_RUNNING, NAV_RECOVERING) or self.pending_navigation):
            return
        self.send_navigation(NAV_PLAN, (event.xdata, event.ydata))

    def send_navigation(self, command, goal=None):
        if not self.device:
            if command != 5: self.nav_status.set('导航：请先连接 USB 串口。')
            return
        try:
            sequence = self.nav_sequence
            frame = navigation_command(command, sequence, goal)
            with self.write_lock:
                if self.device.write(frame) != len(frame): raise OSError('命令未完整发送')
            if command != 5:
                self.nav_sequence = (sequence + 1) & 255
                self.pending_navigation = (command, sequence, time.monotonic())
                self.nav_status.set('导航：命令已发送，等待板端确认。')
                if command == NAV_PLAN:
                    self.requested_plan = sequence
        except Exception as exc:
            self.nav_status.set('导航命令发送失败：' + str(exc))

    def refresh(self):
        try:
            from serial.tools import list_ports
            ports = [p.device for p in list_ports.comports()]
            self.ports['values'] = ports
            if not self.port.get() and ports: self.port.set(ports[0])
        except ImportError:
            self.status.set('缺少 pyserial：请运行 python -m pip install pyserial')

    def clear(self):
        with self.map_lock: self.latest_map = self.latest_path = None
        if self.grid: self.grid.close()
        self.map_span = BOARD_MAP_SPAN
        self.grid = None; self.cells = np.zeros((BOARD_SNAPSHOT_SIZE, BOARD_SNAPSHOT_SIZE), dtype=np.uint8)
        self.count = 0; self.last = None; self.gaps = 0; self.synced = False
        self.map_pose = None
        self.requested_plan = None
        if hasattr(self, 'path_line'):
            self.path_line.set_data([], [])
            self.goal_dot.set_data([], [])
        self.draw(None)

    def angle_changed(self, _event=None):
        self.clear()
        self.status.set('角度方向已更改并清空电脑地图；电脑端反向时与板端地图不同。')

    def connect(self):
        if self.device: return
        try:
            baud = int(self.baud.get().strip())
            if baud <= 0:
                raise ValueError('波特率必须是大于 0 的整数')
        except ValueError:
            messagebox.showerror('波特率错误', '请输入大于 0 的整数波特率。', parent=self.win); return
        try:
            import serial
            self.device = serial.Serial(self.port.get(), baud, timeout=0.02, write_timeout=0.2)
        except Exception as exc:
            messagebox.showerror('串口连接失败', str(exc), parent=self.win); return
        self.stop.clear(); self.parser = StreamParser(); self.queue = queue.Queue(maxsize=64); self.clear()
        log = None
        directory = Path(__file__).resolve().parent / 'out' / 'slam_diagnostics'
        path = directory / f'slam_{datetime.now():%Y%m%d_%H%M%S_%f}.csv'
        try:
            directory.mkdir(parents=True, exist_ok=True)
            log = SlamDiagnosticLog(path)
            self.log_status.set(f'自动保存诊断日志 · {path.name}')
        except OSError as exc:
            self.log_status.set(f'无法创建诊断日志 · {exc}')
        self.worker = threading.Thread(target=self.read_loop, args=(log,), daemon=True); self.worker.start()
        self.connected_at = time.monotonic()
        self.nav_status.set('导航：等待板端状态。')
        self.write_navigation_aux(NAV_GET_PATH, 0)
        self.status.set(f'已连接 {self.port.get()}，等待板端地图快照；请确认烧录了支持快照的固件。')

    def post_event(self, event):
        # Maps have a separate latest-only slot, so drawing cannot backlog USB.
        try: self.queue.put_nowait(event)
        except queue.Full:
            try: self.queue.get_nowait()
            except queue.Empty: pass
            self.queue.put_nowait(event)

    def read_loop(self, log=None):
        last_heartbeat = 0.0
        log_failed = False
        try:
            while not self.stop.is_set():
                now = time.monotonic()
                if now - last_heartbeat >= 0.2:
                    with self.write_lock:
                        frame = navigation_command(5, 0)
                        if self.device.write(frame) != len(frame): raise OSError('心跳未完整发送')
                    last_heartbeat = now
                waiting = getattr(self.device, 'in_waiting', 0)
                read_size = min(32768, waiting) if isinstance(waiting, int) and waiting > 0 else 4096
                data = self.device.read(read_size)
                for frame in self.parser.feed(data):
                    if log is not None and not log_failed:
                        try:
                            log.record(frame)
                        except OSError as exc:
                            log_failed = True
                            self.post_event(('log_error', str(exc)))
                    if frame[0] == 'map':
                        with self.map_lock: self.latest_map = frame
                    elif frame[0] == 'path':
                        with self.map_lock: self.latest_path = frame
                    elif frame[0] == 'navigation': self.post_event(frame)
        except Exception as exc:
            if not self.stop.is_set(): self.post_event(('error', str(exc)))
        finally:
            if log is not None:
                try:
                    log.close()
                except OSError as exc:
                    self.post_event(('log_error', str(exc)))

    def write_navigation_aux(self, command, sequence):
        """发送路径同步帧，保留普通导航命令的确认状态。"""
        if not self.device:
            return
        try:
            frame = navigation_command(command, sequence)
            with self.write_lock:
                if self.device.write(frame) != len(frame): raise OSError('命令未完整发送')
        except OSError as exc:
            self.status.set('路径同步失败：' + str(exc))

    def tick(self):
        if not self.win.winfo_exists(): return
        now = time.monotonic()
        if self.pending_navigation and now-self.pending_navigation[2] > 2:
            self.pending_navigation = None
            self.nav_status.set('导航：未收到命令确认，请检查板端状态后重试。')
        pose = None; received = False
        with self.map_lock:
            latest = self.latest_map; self.latest_map = None
            latest_path = self.latest_path; self.latest_path = None
        if latest is not None:
            _, self.last, pose, self.cells = latest[:4]
            self.map_span = latest[4] if len(latest)>4 else BOARD_MAP_SPAN
            self.count += 1; received = True
        for _ in range(500):
            try: item = self.queue.get_nowait()
            except queue.Empty: break
            if item[0] == 'error': self.status.set('串口异常：' + item[1]); self.disconnect(); break
            if item[0] == 'log_error':
                self.log_status.set(f'诊断日志写入失败 · {item[1]}')
                continue
            if item[0] == 'navigation':
                _, cmd, seq, state, error, count, target = item
                self.last_nav_received = now
                self.nav_state = state
                if self.pending_navigation and self.pending_navigation[:2] == (cmd, seq):
                    self.pending_navigation = None
                if count == 0:
                    self.path_line.set_data([], [])
                    self.goal_dot.set_data([], [])
                    self.canvas.draw_idle()
                state_label = NAV_STATES[state] if state < len(NAV_STATES) else f'状态码 {state}'
                error_label = NAV_ERRORS[error] if error < len(NAV_ERRORS) else f'原因码 {error}'
                self.last_nav_summary = f'{state_label}；{error_label}；路径点 {count}，目标 {min(target+1, count)}/{count}'
                self.nav_status.set(f'导航：{self.last_nav_summary}')
                continue
            _, seq, pose, self.cells = item[:4]
            self.map_span = item[4] if len(item)>4 else BOARD_MAP_SPAN
            self.last = seq; self.count += 1; received = True
        if received:
            self.last_map_received = now
            self.map_pose = pose
            self.draw(pose)
            snapshot_id = latest[5][0] if latest is not None and len(latest) == 6 else self.count
            self.status.set(f'显示板端闭运算地图；快照 {snapshot_id}，板端帧 {self.last}，CRC/格式错误 {self.parser.bad}')
        since_status = self.last_nav_received or self.connected_at
        if self.device and since_status and now - since_status > 2:
            map_info = '，地图仍在刷新' if self.last_map_received and now - self.last_map_received <= 2 else ''
            previous = f'上次收到：{self.last_nav_summary}' if self.last_nav_summary else ''
            self.nav_status.set(f'导航：状态帧超时{map_info}。{previous}')
        if latest_path is not None and self.device:
            _, seq, points = latest_path
            if self.requested_plan is None or seq == self.requested_plan:
                x, y = zip(*points)
                self.path_line.set_data(x, y)
                self.goal_dot.set_data(x[-1:], y[-1:])
                self.canvas.draw()
                self.write_navigation_aux(NAV_PATH_RECEIVED, seq)
        self.win.after(50, self.tick)

    def draw(self, pose):
        cfg = real_map_settings(); cells = self.cells
        cfg['height'], cfg['width'] = cells.shape
        span = getattr(self, 'map_span', BOARD_MAP_SPAN)
        cfg['origin_x'] = cfg['origin_y'] = -span/2
        cfg['resolution'] = span / cells.shape[1]
        values = np.where(cells >= 2, 0.0, np.where(cells == 1, 1.0, 0.5))
        extent = (cfg['origin_x'], cfg['origin_x'] + cfg['width'] * cfg['resolution'],
                  cfg['origin_y'], cfg['origin_y'] + cfg['height'] * cfg['resolution'])
        if not hasattr(self, 'map_image'):
            self.map_image = self.ax.imshow(values, origin='lower', extent=extent,
                                            cmap='gray', vmin=0, vmax=1, interpolation='nearest')
            self.box_artist = PatchCollection([], facecolor='none', edgecolor='#ff9e00', linewidth=1.0)
            self.ax.add_collection(self.box_artist)
            self.pose_dot, = self.ax.plot([], [], 'ro', markersize=4, zorder=5)
            self.pose_heading, = self.ax.plot([], [], color='red', linewidth=2, zorder=5)
            self.ax.set_xlim(MAP_VIEW_LIMITS)
            self.ax.set_ylim(MAP_VIEW_LIMITS)
            self.ax.set_xlabel('X (m)'); self.ax.set_ylabel('Y (m)'); self.ax.set_aspect('equal')
            self._last_extent = extent
        self.map_image.set_data(values)
        if getattr(self, '_last_extent', None) != extent:
            self.map_image.set_extent(extent)
            self._last_extent = extent
        boxes = [Rectangle((extent[0] + x0 * cfg['resolution'], extent[2] + y0 * cfg['resolution']),
                           (x1-x0) * cfg['resolution'], (y1-y0) * cfg['resolution'])
                 for x0, y0, x1, y1 in obstacle_boxes(cells == 2)]
        self.box_artist.set_paths(boxes)
        self.pose_dot.set_data([pose[0]] if pose else [], [pose[1]] if pose else [])
        if pose:
            self.pose_heading.set_data(
                [pose[0], pose[0] + 0.45 * math.cos(pose[2])],
                [pose[1], pose[1] + 0.45 * math.sin(pose[2])]
            )
        else:
            self.pose_heading.set_data([], [])
        self.canvas.draw_idle()

    def disconnect(self):
        self.pending_navigation = None
        self.last_nav_received = 0
        self.last_map_received = 0
        self.connected_at = 0
        self.last_nav_summary = ''
        self.nav_state = 0
        self.stop.set()
        if self.device:
            self.device.close()
            if self.worker: self.worker.join(timeout=1)
            self.device = None

    def close(self):
        self.disconnect()
        if self.grid: self.grid.close()
        self.win.destroy()
