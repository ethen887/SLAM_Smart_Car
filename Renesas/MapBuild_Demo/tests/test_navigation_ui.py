import struct
import tkinter as tk
import unittest
from types import SimpleNamespace
from unittest.mock import Mock

from real_mapping import (NAV_PATH_RECEIVED, NAV_PLAN, NAV_PREVIEW, NAV_READY, NAV_RECOVERING,
                          RealMappingWindow, StreamParser, crc16, navigation_command)


def path_frame(seq, points):
    payload = struct.pack('<BBBBH', ord('P'), 1, seq, 0, len(points))
    payload += b''.join(struct.pack('<ff', *point) for point in points)
    body = struct.pack('<H', len(payload)) + payload
    return b'\xa5\x5a' + body + struct.pack('<H', crc16(body))

def status_frame(state, error):
    body = struct.pack('<HBBBBBBHH', 10, ord('N'), 1, 7, 0, state, error, 2, 1)
    return b'\xa5\x5a' + body + struct.pack('<H', crc16(body))


class NavigationUITest(unittest.TestCase):
    def test_split_path_and_bad_crc(self):
        points = ((0, 0), (0.25, 0.5))
        frame = path_frame(42, points)
        for cut in range(1, len(frame)):
            parser = StreamParser()
            self.assertEqual(parser.feed(frame[:cut]), [])
            self.assertEqual(parser.feed(frame[cut:]), [('path', 42, points)])
        damaged = frame[:-1] + bytes([frame[-1] ^ 1])
        parser = StreamParser()
        self.assertEqual(parser.feed(damaged + frame), [('path', 42, points)])
        self.assertEqual(parser.feed(path_frame(0, ((float('nan'), 0),))), [])

    def test_map_goal_preview_and_board_status(self):
        root = tk.Tk()
        root.withdraw()
        window = RealMappingWindow(root, 'unused.dll')
        try:
            root.update()
            device = window.device = Mock()
            device.write.side_effect = len
            click = SimpleNamespace(inaxes=window.ax, button=1, xdata=0.25, ydata=-0.5)
            window.select_goal(click)
            device.write.assert_not_called()
            window.map_pose = (0, 0, 0)
            window.select_goal(click)
            device.write.assert_called_once_with(navigation_command(NAV_PLAN, 0, (0.25, -0.5)))
            self.assertEqual(struct.unpack_from('<ff', device.write.call_args.args[0], 8), (0.25, -0.5))
            window.latest_path = ('path', 255, ((0, 0), (0.5, 0.5)))
            window.tick()
            self.assertEqual(len(window.path_line.get_xdata()), 0)
            self.assertEqual(device.write.call_count, 1)
            points = ((0, 0), (0.25, -0.5))
            window.latest_path = ('path', 0, points)
            window.queue.put(('navigation', NAV_PLAN, 0, NAV_PREVIEW, 0, 2, 0))
            window.tick()
            self.assertEqual(tuple(window.path_line.get_xdata()), (0, 0.25))
            self.assertEqual(tuple(window.goal_dot.get_ydata()), (-0.5,))
            self.assertEqual(device.write.call_args.args[0], navigation_command(NAV_PATH_RECEIVED, 0))
            window.queue.put(('navigation', NAV_PLAN, 0, NAV_READY, 0, 2, 0))
            window.tick()
            self.assertIn('按手柄 START 发车', window.nav_status.get())
            device.write.reset_mock()
            window.queue.put(('navigation', 7, 0, NAV_RECOVERING, 9, 2, 1))
            window.tick()
            self.assertIn('自主恢复中', window.nav_status.get())
            self.assertIn('未找到通往终点的路线', window.nav_status.get())
            for error, reason in ((2, '等待有效地图位姿'), (11, '底盘里程计缺失或超时'),
                                  (12, '等待足够的里程计样本'), (13, '等待车身停稳'), (14, '等待新的雷达观测'),
                                  (15, '定位未确认'), (16, '停车重规划')):
                window.queue.put(window.parser.feed(status_frame(NAV_RECOVERING, error))[0])
                window.tick()
                self.assertIn(reason, window.nav_status.get())
            window.queue.put(window.parser.feed(status_frame(42, 99))[0])
            window.tick()
            self.assertIn('状态码 42', window.nav_status.get())
            self.assertIn('原因码 99', window.nav_status.get())
            window.last_map_received = window.last_nav_received
            window.last_nav_received -= 3
            window.tick()
            self.assertIn('地图仍在刷新', window.nav_status.get())
            self.assertIn('原因码 99', window.nav_status.get())
            window.select_goal(click)
            device.write.assert_not_called()
            window.disconnect()
            device.close.assert_called_once()
            device.write.assert_not_called()
        finally:
            root.destroy()
