import csv
from pathlib import Path
import queue
import threading
import math
import struct
import tempfile
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch
import numpy as np
from matplotlib.figure import Figure
from real_mapping import RealMappingWindow, SlamDiagnosticLog, StreamParser, crc16, map_rays, relative_pose, real_map_settings, obstacle_boxes, navigation_command
from simulation import Grid, defaults
from run_demo import build


def packet(seq=1):
    payload = struct.pack('<IfffBffff', seq, 0.5, -0.25, 0.1, 2, 0.0, 1.0, 1.57, 2.0)
    body = struct.pack('<H', len(payload)) + payload
    return b'\xa5\x5a' + body + struct.pack('<H', crc16(body))


class RealStreamTest(unittest.TestCase):
    def test_navigation_status_interleaves_map_and_resynchronizes(self):
        payload = b'N\x01' + struct.pack('<BBBBHH', 3, 42, 7, 2, 123, 10)
        body = struct.pack('<H', len(payload)) + payload
        status = b'\xa5\x5a' + body + struct.pack('<H', crc16(body))
        bad = bytearray(status); bad[-1] ^= 1
        parser = StreamParser()
        self.assertEqual(parser.feed(status[:5]), [])
        rows = parser.feed(status[5:] + bytes(bad) + packet(99))
        self.assertEqual(rows[0], ('navigation', 3, 42, 7, 2, 123, 10))
        self.assertEqual(rows[1][0], 99)
        self.assertGreater(parser.bad, 0)

    def test_command_write_requires_board_confirmation(self):
        frame = navigation_command(4, 255)
        self.assertEqual(frame[:8], b'\xa5\x5a\x04\x00N\x01\x04\xff')
        self.assertEqual(crc16(frame[2:-2]), int.from_bytes(frame[-2:], 'little'))
        window = SimpleNamespace(device=Mock(), nav_sequence=255, nav_status=Mock(), write_lock=threading.Lock())
        window.device.write.return_value = 10
        RealMappingWindow.send_navigation(window, 4)
        self.assertEqual(window.nav_sequence, 0)
        self.assertEqual(window.pending_navigation[:2], (4, 255))
        window.device.write.assert_called_once_with(frame)

    def test_distinct_collision_statuses(self):
        for error in (5, 8, 9):
            payload = b'N\x01' + struct.pack('<BBBBHH', 3, 42, 4, error, 46, 4)
            body = struct.pack('<H', len(payload)) + payload
            wire = b'\xa5\x5a' + body + struct.pack('<H', crc16(body))
            self.assertEqual(StreamParser().feed(wire), [('navigation', 3, 42, 4, error, 46, 4)])

    def test_crc_standard_vector(self):
        self.assertEqual(crc16(b'123456789'), 0x4b37)

    def test_diagnostic_log_records_repeated_navigation_status(self):
        frame = ('navigation', 7, 0, 7, 15, 20, 4)
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'slam.csv'
            log = SlamDiagnosticLog(path)
            try:
                with patch('real_mapping.time.time_ns', side_effect=(1, 500_000_001, 1_000_000_001)):
                    for _ in range(3):
                        log.record(frame)
            finally:
                log.close()
            with path.open(encoding='utf-8', newline='') as stream:
                rows = list(csv.DictReader(stream))
        self.assertEqual([row['pc_receive_unix_ns'] for row in rows], ['1', '1000000001'])
        self.assertEqual([row['navigation_error'] for row in rows], ['15', '15'])
        self.assertEqual(crc16(b''), 0xffff)

    def test_relocalization_trace_preserves_rejected_candidate(self):
        base = struct.pack('<2sBBIQIII8f', b'D\x02', 1, 2, 17, 250000, 12, 0, 3,
                           3.0, -2.5, 0.0, 3.0, -2.5, 0.0, 0.765, 0.875)
        trace = struct.pack('<8fBBHB3x', 3.25, -2.5, 0.375, 0.5, 0.625, 0.75,
                            float('nan'), float('nan'), 2, 13, 0xffff, 0)
        body = struct.pack('<H', len(base + trace)) + base + trace
        wire = b'\xa5\x5a' + body + struct.pack('<H', crc16(body))
        parser = StreamParser()
        self.assertEqual(parser.feed(wire[:65]), [])
        trace_frames = parser.feed(wire[65:] + packet(99))
        self.assertEqual(trace_frames[1][0], 99)
        self.assertEqual(parser.bad, 0)
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'slam.csv'
            log = SlamDiagnosticLog(path)
            try:
                log.record(trace_frames[0])
            finally:
                log.close()
            with path.open(encoding='utf-8', newline='') as stream:
                row = next(csv.DictReader(stream))
        self.assertEqual(row['match_result'], 'fallback')
        self.assertEqual(row['match_stage'], 'near_confirm')
        self.assertEqual(row['match_decision'], 'confirmation_yaw_mismatch')
        self.assertEqual([row[k] for k in ('candidate_x_m', 'candidate_y_m', 'candidate_yaw_rad')],
                         ['3.25', '-2.5', '0.375'])
        self.assertEqual(row['after_yaw_rad'], '0.0')
        self.assertEqual(row['ray_score'], '0.75')
        self.assertEqual(row['sweep_slot'], '')
        self.assertEqual(row['sweep_best_score'], '')

    def test_reader_keeps_latest_map_and_heartbeat_without_gui_tick(self):
        window = RealMappingWindow.__new__(RealMappingWindow)
        window.stop = threading.Event(); window.write_lock = threading.Lock()
        window.map_lock = threading.Lock(); window.latest_map = None
        window.queue = queue.Queue(maxsize=64); window.parser = Mock()
        window.device = Mock(); window.device.write.return_value = 10
        calls = 0
        def read(size):
            nonlocal calls
            calls += 1
            if calls == 300: window.stop.set()
            return b'data'
        window.device.read.side_effect = read
        window.parser.feed.side_effect = lambda data: [('map', calls, None, np.zeros((300, 300), dtype=np.uint8))]
        with patch('real_mapping.time.monotonic', side_effect=[i*.1 for i in range(300)]):
            window.read_loop()
        self.assertEqual(window.latest_map[1], 300)
        self.assertTrue(window.queue.empty())
        self.assertGreater(window.device.write.call_count, 100)
        for call in window.device.write.call_args_list:
            self.assertEqual(call.args[0], navigation_command(5, 0))

    def test_boxes_diagonal_merging_and_area_filter(self):
        mask = np.array([[1, 0, 0, 1], [0, 1, 1, 0], [0, 0, 0, 0], [1, 0, 0, 0]], dtype=bool)
        self.assertEqual(obstacle_boxes(mask), [(0, 0, 4, 2), (0, 3, 1, 4)])
        self.assertEqual(obstacle_boxes(mask, 2), [(0, 0, 4, 2)])
        self.assertEqual(obstacle_boxes(np.ones((300, 300), dtype=bool)), [(0, 0, 300, 300)])

    def test_real_map_covers_eighteen_meters(self):
        cfg = real_map_settings()
        self.assertAlmostEqual(cfg['width'] * cfg['resolution'], 18.0)
        self.assertAlmostEqual(cfg['height'] * cfg['resolution'], 18.0)
        self.assertEqual((cfg['width'], cfg['height']), (450, 450))
        self.assertEqual(cfg['resolution'], 0.04)
        self.assertEqual((cfg['origin_x'], cfg['origin_y']), (-9.0, -9.0))

    def test_first_pose_centers_map_without_rotating_frame(self):
        origin = (3.0, -5.0)
        self.assertEqual(relative_pose((3.0, -5.0, 1.2), origin), (0.0, 0.0, 1.2))
        self.assertEqual(relative_pose((4.0, -3.0, -2.0), origin), (1.0, 2.0, -2.0))

    def test_clockwise_lidar_wall_stays_fixed_during_turn(self):
        lib = build().with_name('libmapreal.dll' if __import__('sys').platform == 'win32' else 'libmapreal.so')
        grid = Grid(lib, defaults()['map'])
        try:
            # A wall point at (1, 0): clockwise raw angle advances as the car turns left.
            for frame, yaw in enumerate((0, math.pi / 2, -math.pi / 2), 1):
                rays = map_rays([(yaw, 1.0, 1)], reverse=True)
                grid.update((0, 0, yaw), rays, frame)
            cells = grid.snapshot()
            self.assertGreater(cells['log'][50, 70], 2.0)
            self.assertFalse(cells['seen'][50, 30])
        finally:
            grid.close()

    def test_fixed_map_view_and_rotating_heading(self):
        cells = np.zeros((300, 300), dtype=np.uint8)
        cells[0, 1] = 2
        window = SimpleNamespace(
            cells=cells, map_span=24.0,
            ax=Figure().add_subplot(111), canvas=SimpleNamespace(draw_idle=Mock()))
        RealMappingWindow.draw(window, (0, 0, 0))
        image = np.array(window.ax.images[0].get_array())
        self.assertEqual(window.ax.images[0].get_cmap().name, 'gray')
        self.assertLess(image[0, 1], image[0, 0])  # Occupied has lower brightness.
        self.assertLess(window.ax.images[0].cmap(image[0, 1])[0],
                        window.ax.images[0].cmap(image[0, 0])[0])  # And is darker.
        np.testing.assert_allclose(window.pose_heading.get_data(), ([0, 0.45], [0, 0]), atol=1e-8)
        RealMappingWindow.draw(window, (0, 0, math.pi / 2))
        np.testing.assert_array_equal(image, window.ax.images[0].get_array())
        self.assertEqual(tuple(window.map_image.get_extent()), (-12, 12, -12, 12))
        self.assertEqual(window.ax.get_xlim(), (-9, 9))
        self.assertEqual(window.ax.get_ylim(), (-9, 9))
        np.testing.assert_allclose(window.pose_heading.get_data(), ([0, 0], [0, 0.45]), atol=1e-8)
        window.map_span = 14.0
        window.cells = np.zeros((175, 175), dtype=np.uint8)
        RealMappingWindow.draw(window, (0, 0, 0))
        self.assertEqual(tuple(window.map_image.get_extent()), (-7, 7, -7, 7))
        window.map_span = 18.0
        window.cells = np.zeros((225, 225), dtype=np.uint8)
        RealMappingWindow.draw(window, (0, 0, 0))
        self.assertEqual(tuple(window.map_image.get_extent()), (-9, 9, -9, 9))
        self.assertEqual(window.ax.get_xlim(), (-9, 9))
        self.assertEqual(window.ax.get_ylim(), (-9, 9))

    def test_snapshot_fragmented_and_reconnect(self):
        cells = np.zeros(10000, dtype=np.uint8)
        cells[0:4] = [0, 1, 2, 3]
        packed = (cells.reshape(-1, 4) * np.array([1, 4, 16, 64], dtype=np.uint8)).sum(axis=1).astype(np.uint8)
        payload = b'M\x03' + struct.pack('<IfffB', 1234, 0.1, -0.2, 0.3, 1) + packed.tobytes()
        body = struct.pack('<H', len(payload)) + payload
        wire = b'\xa5\x5a' + body + struct.pack('<H', crc16(body))
        parser = StreamParser()
        self.assertEqual(parser.feed(wire[:1000]), [])
        row, = parser.feed(wire[1000:])
        self.assertEqual(row[:2], ('map', 1234))
        self.assertEqual(row[4], 6.0)
        np.testing.assert_array_equal(row[3].ravel()[:4], [0, 1, 2, 3])
        self.assertEqual(StreamParser().feed(wire)[0][1], 1234)

    def test_large_snapshot_chunks_and_last_cell(self):
        cells = np.zeros(90000, dtype=np.uint8)
        cells[0:4] = [0, 1, 2, 3]; cells[-4:] = [3, 2, 1, 0]
        packed = (cells.reshape(-1, 4) * np.array([1, 4, 16, 64], dtype=np.uint8)).sum(axis=1).astype(np.uint8)
        payload = b'M\x06' + struct.pack('<IfffB', 42, 1.0, -2.0, 0.3, 1) + packed.tobytes()
        body = struct.pack('<H', len(payload)) + payload
        wire = b'\xa5\x5a' + body + struct.pack('<H', crc16(body))
        self.assertEqual(len(wire), 22525)
        parser = StreamParser(); rows = []
        for start in range(0, len(wire), 1024): rows.extend(parser.feed(wire[start:start+1024]))
        self.assertEqual(len(rows), 1)
        self.assertEqual(rows[0][3].shape, (300, 300))
        np.testing.assert_array_equal(rows[0][3].ravel(), cells)
        self.assertEqual(rows[0][4], 24.0)
        for version, span in ((4, 6.0), (5, 12.0)):
            with self.subTest(version=version):
                legacy = bytearray(wire)
                legacy[5] = version
                legacy[-2:] = struct.pack('<H', crc16(legacy[2:-2]))
                self.assertEqual(StreamParser().feed(legacy)[0][4], span)
        self.assertEqual(parser.bad, 0)

    def test_snapshots_interleaved_with_navigation_path(self):
        def framed(payload):
            body = struct.pack('<H', len(payload)) + payload
            return b'\xa5\x5a' + body + struct.pack('<H', crc16(body))

        path = framed(b'P\x01\x2a\x00' + struct.pack('<H', 490) + struct.pack('<ff', 1.0, -2.0) * 490)
        layouts = ((7, 125, 10.0, len(path)), (8, 175, 14.0, 7682),
                   (9, 175, 14.0, 7702), (10, 225, 18.0, 12702))
        for version, size, span, wire_size in layouts:
            with self.subTest(version=version):
                # The last byte contains one cell and three zero padding pairs.
                cells = np.zeros(size * size, dtype=np.uint8)
                cells[:4] = [0, 1, 2, 3]
                cells[-1] = 2
                groups = np.pad(cells, (0, 3)).reshape(-1, 4)
                packed = (groups * np.array([1, 4, 16, 64], dtype=np.uint8)).sum(axis=1).astype(np.uint8)
                payload = bytes((ord('M'), version)) + struct.pack('<IfffB', 42, 1.0, -2.0, 0.25, 1)
                metadata = (7, 110_000, 2, 3)
                trailer = struct.pack('<IQII', *metadata) if version >= 9 else b''
                snapshot = framed(payload + packed.tobytes() + trailer)
                self.assertEqual(len(snapshot), wire_size)
                parser = StreamParser()
                self.assertEqual(parser.feed(snapshot[:5]), [])
                row, decoded_path = parser.feed(snapshot[5:] + path)
                self.assertEqual(row[:3], ('map', 42, (1.0, -2.0, 0.25)))
                self.assertEqual(row[3].shape, (size, size))
                np.testing.assert_array_equal(row[3].ravel(), cells)
                self.assertEqual(row[4], span)
                if version >= 9:
                    self.assertEqual(row[5], metadata)
                self.assertEqual(decoded_path, ('path', 42, ((1.0, -2.0),) * 490))
                self.assertEqual(parser.bad, 0)

    def test_reader_logs_all_v10_snapshots_and_actual_loop_commit(self):
        def framed(payload):
            body = struct.pack('<H', len(payload)) + payload
            return b'\xa5\x5a' + body + struct.pack('<H', crc16(body))

        def snapshot(snapshot_id, board_us, revision, first_cells):
            header = b'M\x0a' + struct.pack('<IfffB', 42, 1.0, -2.0, 0.25, 1)
            grid = bytes([first_cells]) + bytes(12656)
            return framed(header + grid + struct.pack('<IQII', snapshot_id, board_us, revision, 3))

        def diagnostic(kind, flags, event_id, board_us, revision, snapshot_id):
            return framed(struct.pack('<2sBBIQIII8f', b'D\x01', kind, flags, event_id, board_us,
                                      42, revision, snapshot_id, 0.5, 1.0, 0.25,
                                      0.75, 1.25, 0.5, 0.875, 0.75))

        first = snapshot(7, 110_000, 0, 2)
        preview = framed(b'P\x01' + struct.pack('<BBH4f', 42, 0, 2, -2.5, -3.0, -6.0, -1.25))
        recovering = framed(struct.pack('<2sBBBBHH', b'N\x01', 7, 0, 7, 11, 327, 0))
        resumed = framed(struct.pack('<2sBBBBHH', b'N\x01', 7, 0, 3, 0, 170, 0))
        chunks = iter([diagnostic(1, 26, 8, 100_000, 0, 6) + first[:83],
                       first[83:] + diagnostic(2, 16, 9, 120_000, 1, 7) + snapshot(8, 130_000, 1, 12),
                       preview + preview + recovering + recovering + resumed])
        window = RealMappingWindow.__new__(RealMappingWindow)
        window.stop = threading.Event()
        window.write_lock = threading.Lock()
        window.map_lock = threading.Lock()
        window.latest_map = None
        window.queue = queue.Queue(maxsize=64)
        window.parser = StreamParser()
        window.device = Mock()
        window.device.write.return_value = 10

        def read(_size):
            data = next(chunks, None)
            if data is None:
                window.stop.set()
                return b''
            return data

        window.device.read.side_effect = read
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'slam.csv'
            window.read_loop(SlamDiagnosticLog(path))
            with path.open(encoding='utf-8', newline='') as stream:
                rows = list(csv.DictReader(stream))

        self.assertEqual(window.queue.qsize(), 3)
        self.assertEqual(window.parser.bad, 0)
        self.assertEqual(window.latest_map[5], (8, 130_000, 1, 3))
        self.assertEqual([(row['event'], row['navigation_state'], row['navigation_error'],
                           row['navigation_path_points']) for row in rows[-2:]],
                         [('navigation', '7', '11', '327'), ('navigation', '3', '0', '170')])
        plan = rows[-3]
        self.assertEqual((plan['event'], plan['navigation_sequence'], plan['navigation_path_points']),
                         ('path', '42', '2'))
        self.assertEqual((plan['before_x_m'], plan['before_y_m'], plan['after_x_m'], plan['after_y_m']),
                         ('-2.5', '-3.0', '-6.0', '-1.25'))
        rows = rows[:-3]
        self.assertEqual([row['event'] for row in rows], ['match', 'snapshot', 'loop_commit', 'snapshot'])
        self.assertEqual([row['scan_id'] for row in rows], ['42'] * 4)
        self.assertEqual([row['map_revision'] for row in rows], ['0', '0', '1', '1'])
        self.assertEqual([row['snapshot_id'] for row in rows], ['6', '7', '7', '8'])
        self.assertEqual([row['board_us'] for row in rows], ['100000', '110000', '120000', '130000'])
        self.assertEqual(rows[0]['match_result'], 'accepted')
        self.assertEqual(rows[0]['score'], '0.875')
        self.assertEqual(rows[0]['before_x_m'], '0.5')
        self.assertEqual(rows[0]['after_x_m'], '0.75')
        self.assertEqual(rows[-1]['occupied_added'], '1')
        self.assertEqual(rows[-1]['occupied_removed'], '1')
        self.assertEqual((rows[-1]['after_x_m'], rows[-1]['after_y_m'], rows[-1]['after_yaw_rad']),
                         ('1.0', '-2.0', '0.25'))

    def test_obstacle_boxes_use_closed_cells(self):
        mask = np.zeros((8, 8), dtype=bool)
        mask[1, 1:4] = True; mask[5:7, 6] = True
        self.assertEqual(obstacle_boxes(mask), [(1, 1, 4, 2), (6, 5, 7, 7)])

    def test_fragmented_and_coalesced(self):
        parser = StreamParser(); frame = packet()
        self.assertEqual(parser.feed(frame[:11]), [])
        rows = parser.feed(frame[11:] + packet(2))
        self.assertEqual([r[0] for r in rows], [1, 2])
        self.assertEqual(rows[0][1][:2], (0.5, -0.25))
        self.assertTrue(math.isclose(rows[0][2][1][0], 1.57, abs_tol=1e-6))

    def test_bad_crc_resync(self):
        bad = bytearray(packet()); bad[10] ^= 1
        parser = StreamParser()
        rows = parser.feed(b'junk' + bad + packet(3))
        self.assertEqual([r[0] for r in rows], [3])
        self.assertGreater(parser.bad, 0)


if __name__ == '__main__': unittest.main()
