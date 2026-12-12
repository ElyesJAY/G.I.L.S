"""Régressions du pilotage série, sans ESP32 ni dépendance externe.

Depuis la racine : python3 -B -m unittest discover -s web_ui/tests -v
Le scénario mécanique complet reste couvert par Gilles/tester_hote.sh et simulateur.sh.
"""

import io
import itertools
from pathlib import Path
import sys
import threading
import time
import unittest
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import turret_controller as turret
esp32 = turret.esp32
from http_handlers import WebRequestHandler
from request_validation import ApiError


class SerialTests(unittest.TestCase):
    def setUp(self):
        self.link = object.__new__(turret.SerialLink)
        self.link.fd, self.link.path, self.link.buffer = 123, "/test/serial", b""

    def test_partial_writes_preserve_every_byte(self):
        frame = turret.esp32.build_target_frame(.5, -.4)
        sizes, sent = iter((1, 2, 3)), bytearray()

        def write(fd, remaining):
            size = next(sizes)
            sent.extend(remaining[:size])
            return size

        with mock.patch.object(turret.os, "write", side_effect=write):
            self.link.write(frame)
        self.assertEqual(bytes(sent), frame)

    def test_eagain_retries_the_same_bytes(self):
        frame = turret.ZERO_POSITION_FRAME
        with mock.patch.object(turret.os, "write", side_effect=[BlockingIOError(), len(frame)]) as write:
            with mock.patch.object(turret.select, "select") as wait:
                self.link.write(frame)
        self.assertEqual(write.call_count, 2)
        self.assertEqual(bytes(write.call_args.args[1]), frame)
        wait.assert_called_once()

    def test_blocked_write_has_a_deadline(self):
        clock = itertools.count(0, .03)
        with mock.patch.object(turret.time, "monotonic", side_effect=lambda: next(clock)):
            with mock.patch.object(turret.os, "write", side_effect=BlockingIOError()):
                with mock.patch.object(turret.select, "select"):
                    with self.assertRaises(TimeoutError):
                        self.link.write(turret.ZERO_POSITION_FRAME)

    def test_zero_bytes_written_is_an_error(self):
        with mock.patch.object(turret.os, "write", return_value=0):
            with self.assertRaises(OSError):
                self.link.write(turret.ZERO_POSITION_FRAME)

    def test_close_releases_exclusivity_and_always_closes(self):
        for error in (None, OSError("no exclusive mode")):
            with mock.patch.object(turret.fcntl, "ioctl", side_effect=error) as ioctl:
                with mock.patch.object(turret.os, "close") as close:
                    self.link.close()
            ioctl.assert_called_once_with(123, turret.termios.TIOCNXCL)
            close.assert_called_once_with(123)

    def test_fragmented_report_and_boot_identifier(self):
        chunks = [b"boot log\nP 10 -20 T 100 ", b"200 300 400 G1 42\n"]
        with mock.patch.object(turret.os.path, "exists", return_value=True):
            with mock.patch.object(turret.os, "read", side_effect=chunks):
                self.assertIsNone(self.link.read_positions())
                self.assertEqual(self.link.read_positions(), (10, -20, "T", 42, (10.0, 20.0, 30.0, 40.0)))

    def test_absent_tracking_angles(self):
        with mock.patch.object(turret.os.path, "exists", return_value=True):
            with mock.patch.object(turret.os, "read", return_value=b"P 0 0 C -12 34 - - G1 7\n"):
                self.assertEqual(self.link.read_positions(), (0, 0, "C", 7, (-1.2, 3.4, None, None)))

    def test_legacy_or_invalid_reports_do_not_confirm_a_connection(self):
        data = b"P 0 0\nP 0 0 D - - - -\nP 0 0 X - - - - G1 1\nP 0 0 D - - - - G1 4294967296\n"
        with mock.patch.object(turret.os.path, "exists", return_value=True):
            with mock.patch.object(turret.os, "read", return_value=data):
                self.assertIsNone(self.link.read_positions())


class ObservedLink(turret.SimulatedLink):
    """Liaison espionnée : rapports immédiats, silence et redémarrage injectables."""

    def __init__(self):
        super().__init__()
        self.reports = True
        self.writes = []
        self.closed = False
        self.fail_writes = False

    def write(self, frame):
        self.writes.append((threading.current_thread().name, frame))
        if self.fail_writes:
            raise OSError("injected write failure")
        super().write(frame)

    def read_positions(self):
        self.last_report_at = 0
        report = super().read_positions()
        return report if self.reports else None

    def close(self):
        self.closed = True


class ControllerTests(unittest.TestCase):
    def wait_for(self, condition, timeout=1.5):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if condition():
                return
            time.sleep(.005)
        self.fail("condition not reached before timeout")

    def start_controller(self, link=None):
        link = link or ObservedLink()
        patch = mock.patch.object(turret, "SimulatedLink", return_value=link)
        patch.start()
        self.addCleanup(patch.stop)
        controller = turret.TurretController("sim", lambda line: None)
        self.addCleanup(controller.shutdown)
        controller.start()
        return controller, link

    def test_waits_for_stop_confirmation(self):
        link = ObservedLink()
        link.reports = False
        controller, link = self.start_controller(link)
        self.wait_for(lambda: bool(link.writes))
        self.assertFalse(controller.status()["connected"])
        with self.assertRaises(ApiError):
            controller.set_mode("auto")
        with self.assertRaises(ApiError):
            controller.zero_here()
        link.reports = True
        self.wait_for(lambda: controller.status()["connected"])
        self.assertEqual(controller.status()["tracking"], "D")

    def test_home_goes_to_zero_and_a_key_interrupts_it(self):
        controller, link = self.start_controller()
        self.wait_for(lambda: controller.status()["connected"])
        with self.assertRaises(ApiError):
            turret.TurretController("off", lambda line: None).go_home()  # jamais sans tourelle connectée
        link.pitch, link.yaw = 300.0, -900.0
        controller.set_mode("auto")
        controller.go_home()
        self.assertEqual(controller.status()["mode"], "manual")  # le retour coupe le suivi auto
        self.assertEqual(controller.status()["command"]["label"], "retour en position initiale")
        goto = esp32.build_goto_frame(0, 0, turret.MANUAL_SPEEDS_US["normal"])
        self.wait_for(lambda: any(frame == goto for _, frame in link.writes))
        self.wait_for(lambda: not controller.status()["homing"], timeout=5)
        self.assertEqual((round(link.pitch), round(link.yaw)), (0, 0))

        link.pitch = 200.0
        controller.go_home()
        controller.set_manual_keys(esp32.KEY_UP)  # une flèche reprend la main
        self.assertFalse(controller.status()["homing"])

    def test_goto_frame_encodes_negative_positions(self):
        frame = esp32.build_goto_frame(-5, -12000, 1500)
        self.assertEqual(frame, bytes((0xFF, 0xD0, 0x7F, 0x7F, 0x7B, 0x7F, 0x22, 0x20, 0x0B, 0x5C)))
        self.assertTrue(all(byte <= 0x7F for byte in frame[2:]))

    def test_silent_port_is_closed(self):
        with mock.patch.object(turret, "CONNECT_TIMEOUT_S", .08):
            link = ObservedLink()
            link.reports = False
            controller, link = self.start_controller(link)
            self.wait_for(lambda: link.closed)
            self.assertFalse(controller.status()["connected"])
            self.assertIn("no G1 stop confirmation", controller.status()["error"])

    def test_lost_telemetry_stops_and_disconnects(self):
        with mock.patch.object(turret, "POSITION_STALE_S", .08):
            controller, link = self.start_controller()
            self.wait_for(lambda: controller.status()["connected"])
            controller.set_mode("auto")
            controller.on_target({"ex": .5, "ey": -.3})
            self.wait_for(lambda: controller.status()["tracking"] == "T")
            link.reports = False
            self.wait_for(lambda: link.closed)
            self.assertEqual(controller.status()["mode"], "stop")
            self.assertFalse(link.tracking)

    def test_reboot_on_the_same_port_requires_rearming(self):
        controller, link = self.start_controller()
        self.wait_for(lambda: controller.status()["connected"])
        controller.set_mode("auto")
        controller.on_target({"ex": .5, "ey": -.3})
        self.wait_for(lambda: controller.status()["tracking"] == "T")
        start = len(link.writes)
        link.boot_id += 1
        self.wait_for(lambda: controller.status()["mode"] == "stop" and controller.status()["connected"])
        self.assertFalse(link.tracking)
        self.assertNotIn(turret.esp32.build_auto_tracking_frame(True), [frame for _, frame in link.writes[start:]])
        self.assertIsNone(controller.target_frame)

    def test_tracking_markers_only_in_auto(self):
        controller, link = self.start_controller()
        self.wait_for(lambda: controller.status()["connected"])
        controller.set_mode("auto")
        controller.on_target({"ex": .5, "ey": -.3})
        self.wait_for(lambda: controller.status()["detection"] is not None)
        detection = controller.status()["detection"]
        self.assertGreater(detection["yaw_deg"], 0)  # cible à droite
        self.assertGreater(detection["pitch_deg"], 0)  # cible en haut
        controller.set_mode("stop")
        self.assertIsNone(controller.status()["detection"])
        self.assertIsNone(controller.status()["aim"])

    def test_firmware_watchdog_returns_the_interface_to_stop(self):
        controller, link = self.start_controller()
        self.wait_for(lambda: controller.status()["connected"])
        controller.set_mode("auto")
        self.wait_for(lambda: controller.auto_confirmed)
        link.tracking, link.stop_latched = False, True
        self.wait_for(lambda: controller.status()["mode"] == "stop" and controller.status()["connected"])
        self.assertFalse(link.tracking)
        self.assertFalse(link.stop_latched)

    def test_shutdown_has_one_writer_and_never_reconnects(self):
        controller, link = self.start_controller()
        self.wait_for(lambda: controller.status()["connected"])
        thread = controller.thread
        controller.start()
        self.assertIs(controller.thread, thread)
        controller.set_mode("auto")
        self.wait_for(lambda: link.tracking)
        controller.shutdown()
        count = len(link.writes)
        time.sleep(.08)
        self.assertEqual(len(link.writes), count)
        self.assertFalse(thread.is_alive())
        self.assertFalse(controller.status()["connected"])
        self.assertEqual(controller.status()["mode"], "stop")
        self.assertEqual({name for name, _ in link.writes}, {"turret"})
        self.assertTrue(link.closed)
        self.assertEqual(link.writes[-2][1], turret.esp32.build_auto_tracking_frame(False))

    def test_shutdown_closes_even_if_the_final_write_fails(self):
        controller, link = self.start_controller()
        self.wait_for(lambda: controller.status()["connected"])
        link.fail_writes = True
        controller.shutdown()
        self.assertTrue(link.closed)
        self.assertFalse(controller.thread.is_alive())

    def test_port_search_rotates_between_candidates(self):
        controller = turret.TurretController("auto", lambda line: None)
        with mock.patch.object(turret.glob, "glob", side_effect=lambda pattern: ["/dev/ttyUSB0", "/dev/ttyUSB1"]):
            self.assertEqual([controller._choose_port() for _ in range(3)], ["/dev/ttyUSB0", "/dev/ttyUSB1", "/dev/ttyUSB0"])


class ValidationTests(unittest.TestCase):
    def setUp(self):
        self.controller = turret.TurretController("off", lambda line: None)

    def test_missing_protocol_does_not_break_telemetry(self):
        with mock.patch.object(turret, "esp32", None):
            self.controller.on_target(None)
            self.controller.on_target({"ex": .1, "ey": .2})

    def test_keys_are_bounded_integers(self):
        for value in (-1, 16, 1.5, True, "4", [], float("inf")):
            with self.subTest(value=value), self.assertRaises(ApiError):
                self.controller.set_manual_keys(value)

    def test_settings_validate_before_mutation(self):
        for request in ({"invert_horizontal": "false"}, {"invert_horizontal": True, "manual_speed": []}):
            with self.subTest(request=request), self.assertRaises(ApiError):
                self.controller.update_settings(request)
        self.assertFalse(self.controller.invert_horizontal)

    def test_json_body_must_be_an_object(self):
        handler = object.__new__(WebRequestHandler)
        for data in (b"[]", b"null", b"1"):
            handler.headers = {"Content-Length": str(len(data))}
            handler.rfile = io.BytesIO(data)
            with self.subTest(data=data), self.assertRaises(ApiError):
                handler._read_json_body()

    def test_nonfinite_offsets_are_not_targets(self):
        for value in (float("nan"), float("inf"), float("-inf")):
            with self.subTest(value=value), self.assertRaises(ValueError):
                turret.esp32.build_target_frame(value, 0)
        self.controller.mode, self.controller.ready = "auto", True
        self.controller.on_target({"ex": float("nan"), "ey": 0})
        self.assertEqual(self.controller.target_frame, turret.esp32.NO_TARGET_FRAME)

    def test_manual_mode_does_not_keep_a_target_for_later(self):
        self.controller.on_target({"ex": .5, "ey": 0})
        self.assertIsNone(self.controller.target_frame)
        self.controller.mode, self.controller.ready = "auto", True
        self.controller.on_target({"ex": .5, "ey": 0})
        self.controller.set_mode("stop")
        self.assertIsNone(self.controller.target_frame)

    def test_speed_display_uses_the_moving_axis(self):
        for keys, expected in ((4, 9), (1, 19), (5, 0), (3, 0)):
            self.controller.command = keys, 1500
            self.assertEqual(self.controller.status()["command"]["deg_per_s"], expected)

    def test_simple_simulator_clears_an_absent_target(self):
        link = turret.SimulatedLink()
        link.write(turret.esp32.build_auto_tracking_frame(True))
        link.write(turret.esp32.build_target_frame(.5, -.4))
        link.write(turret.esp32.NO_TARGET_FRAME)
        self.assertIsNone(link.target)


if __name__ == "__main__":
    unittest.main()
