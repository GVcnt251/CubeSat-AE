"""Verifica comandos da interface e registo dos três eixos, sem usar a rede."""
import csv
import io
import os
from pathlib import Path
import struct
import sys
import unittest
from unittest.mock import Mock, patch
os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'groundstation'))
from PyQt5 import QtWidgets
from gs_app import MainWindow
from gs_link import UdpLink
import gs_protocol as P


class Link:
    n_rx=n_tx=0
    def __init__(self):self.frames=[]
    def send_frame(self,make,*args):self.frames.append(make(1,*args))
    def poll(self):return []
    def close(self):pass


class DashboardTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):cls.app=QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    def setUp(self):self.link=Link();self.window=MainWindow(self.link)
    def tearDown(self):self.window.close()

    def click(self,text):
        next(b for b in self.window.findChildren(QtWidgets.QPushButton) if b.text()==text).click()
        return list(P.Parser().feed(self.link.frames[-1]))[0]

    def test_commands_and_advanced_settings(self):
        for text,expected in (('X  -20°',(-20,0)),('X  +20°',(20,0)),('Y  -10°',(0,-10)),('Y  +10°',(0,10))):
            ty,_,payload=self.click(text)
            self.assertEqual(ty,P.SIM_SHOVE_XY);self.assertEqual(struct.unpack('<ff',payload),expected)
        self.window.shove_x.setValue(-35);self.window.shove_y.setValue(17)
        self.assertEqual(struct.unpack('<ff',self.click('Aplicar X + Y')[2]),(-35,17))
        self.window.sp_aim.setValue(7)
        self.assertEqual(self.click('Aplicar pontaria')[0],P.TC_SET_AIM)
        self.click('FIXAR ALVO');self.assertTrue(self.window.track_pending)
        self.assertEqual(self.window.sp_aim.value(),0)
        self.click('IDLE — desligar controlo');self.assertFalse(self.window.track_pending)
        self.assertEqual(self.click('Tapar câmara')[0],P.SIM_COVER)
        self.assertEqual(self.click('Destapar câmara')[2],b'\0')
        texts=[b.text() for b in self.window.findChildren(QtWidgets.QPushButton)]
        self.assertFalse(any('Alvo +' in t or t in ('WHEEL','RATE','HEADING','TRACK') for t in texts))

    def test_three_axis_csv_and_saturation(self):
        w=self.window
        state=P.State(1000,5,1,13,30,0,0,0,0,100,100,.01,22.2,0,0.08)
        w.on_state(state)
        stream=io.StringIO();w.csv_writer=csv.writer(stream)
        multi=P.Sim3(1000,4,(0,0,30),(0,0,0),(1,2,3),(4,5,6),(.01,.02,.03),(0,0,0),(0,0,30))
        w.on_sim3(multi);w.tick()
        row=next(csv.reader(io.StringIO(stream.getvalue())))
        self.assertEqual(len(row),43)
        self.assertEqual([float(row[i]) for i in (7,13,19)],[1,2,3])
        self.assertIn('SATURAÇÃO',w.saturation.text())
        self.assertIn('Z',w.saturation.text())
        w.csv_writer=None
        multi.saturated=32
        w.on_sim3(multi);w.tick()
        self.assertIn('Alívio de momento',w.saturation.text())
        self.assertIn('Z',w.saturation.text())
        self.assertNotIn('SATURAÇÃO',w.saturation.text())
        multi.saturated=36
        w.on_sim3(multi);w.tick()
        self.assertIn('SATURAÇÃO',w.saturation.text()) # Saturação real tem prioridade sobre alívio.

    def test_udp_track_ack_renews_and_displays_wheels_in_rev_s(self):
        link = Mock(spec=UdpLink, seq=42, n_rx=0, n_tx=0, connected=True)
        link.poll.return_value = []
        w = MainWindow(link, environment=1)
        self.addCleanup(w.close)
        w.fix_target()
        self.assertFalse(w.track_lease_active)
        state = P.State(1000, 5, 3, 0, 0, 0, 0, 0, 0, -120, 60, 0, 24, 0, -1)
        link.poll.return_value = [('ack', (P.TC_SET_MODE, 42, 0)), ('state3', (0, 7, [state] * 3))]
        w.tick()
        self.assertTrue(w.track_lease_active)
        self.assertIn('Y  -2.00 / +1.00 rev/s', w.metric_wheel.text())
        link.poll.return_value = []
        w.tick()
        link.send_frame.assert_any_call(P.tc_track_keepalive)
        w.stop_control()
        self.assertFalse(w.track_lease_active)

    def test_track_renews_when_only_telemetry_confirms_entry(self):
        link = Mock(spec=UdpLink, seq=42, n_rx=0, n_tx=0, connected=True)
        link.poll.return_value = []
        w = MainWindow(link, environment=1)
        self.addCleanup(w.close)

        idle = P.State(1000, 1, 0, 8, 0, 0, 0, 0, 0, 0, 0, 0, 24, 0, -1)
        track = P.State(1050, 5, 3, 8, 0, 0, 0, 0, 0, 0, 0, 0, 24, 0, -1)
        latest_idle = P.State(1100, 1, 0, 8, 0, 0, 0, 0, 0, 0, 0, 0, 24, 0, -1)
        w.on_state(idle)
        w.fix_target()
        link.poll.return_value = [('state3', (0, 7, [track] * 3)), ('state', idle)]
        w.tick()
        self.assertTrue(w.track_lease_active)
        self.assertIsNone(w.track_request_seq)

        w.track_ack_deadline = 0.0
        w.next_track_lease = 0.0
        link.send_frame.reset_mock()
        link.poll.return_value = []
        w.tick()
        link.send_frame.assert_any_call(P.tc_track_keepalive)

        link.poll.return_value = [('state', latest_idle)]
        w.tick()
        self.assertFalse(w.track_lease_active)

    def test_live_attitude_follows_the_firmware_calibration(self):
        link = Mock(spec=UdpLink, seq=42, n_rx=0, n_tx=0, connected=True)
        link.poll.return_value = []
        w = MainWindow(link, environment=1)
        self.addCleanup(w.close)

        def receive(t_ms, angles, mode=1, flags=8, imu_status=0):
            states = [P.State(t_ms, mode, 0, flags, angle, 0, 0, 0, 0, 0, 0, 0, 24, 0, -1)
                      for angle in angles]
            link.poll.return_value = [('state', states[2]), ('state3', (imu_status, 0, states))]
            w.tick()

        receive(1000, (20, 0, 0))
        self.assertIn('posição de calibração', w.reference_status.text())
        self.assertEqual(w.relative_labels[0].text(), 'Roll +20.00°')
        self.assertEqual([label.text() for label in w.plane_labels],
                         ['XY 20.00°', 'XZ 20.00°', 'YZ 0.00°'])
        w.cube3d.animate()
        self.assertAlmostEqual(w.cube3d.roll_deg, 20)

        w.recalibrate()
        link.send_frame.assert_any_call(P.tc_recal)
        receive(1050, (20, 0, 0), mode=0, flags=0)
        self.assertIn('a calibração', w.reference_status.text())
        self.assertEqual(w.relative_labels[0].text(), 'Roll —')
        self.assertEqual(w.plane_labels[0].text(), 'XY —')

        receive(2600, (0, 0, 0), imu_status=2)
        self.assertEqual(w.relative_labels[0].text(), 'Roll —')
        receive(2650, (0, 0, 0))
        self.assertEqual(w.relative_labels[0].text(), 'Roll +0.00°')
        self.assertEqual(w.plane_labels[0].text(), 'XY 0.00°')
        w.cube3d.animate()
        self.assertAlmostEqual(w.cube3d.roll_deg, 0)

        receive(2700, (0, 0, -30))
        self.assertEqual(w.relative_labels[2].text(), 'Yaw -30.00°')
        self.assertEqual(w.plane_labels[2].text(), 'YZ 30.00°')

    def test_3d_target_requires_a_recent_accepted_detection(self):
        for environment in (0, 1):
            with self.subTest(environment=environment):
                link = Mock(spec=UdpLink, seq=42, n_rx=0, n_tx=0, connected=True)
                w = MainWindow(link, environment=environment)
                self.addCleanup(w.close)
                cube = w.cube3d
                cube.target_yaw_deg = 70
                cube.roll_deg, cube.pitch_deg, cube.yaw_deg = (12, -20, 35)
                accepted = P.Vision(1000, 1, 1, 1, 160, 120, 0, 0, 40, 100, 10000)
                rejected = P.Vision(1050, 1, 0, 1, 160, 120, 0, 0, 40, 100, 10000)
                for events, visible in [
                    ([], False), ([('vision', accepted)], True),
                    ([('vision', rejected)], False), ([('vision', accepted)], True),
                ]:
                    link.poll.return_value = events
                    w.tick()
                    axis, target = cube.pointing_geometry()
                    self.assertEqual(target is not None, visible)
                    if visible and environment:
                        for actual, expected in zip(target[0], axis[-1]):
                            self.assertAlmostEqual(actual, expected)
                w.vis_times[-1] -= 1
                link.poll.return_value = []
                w.tick()
                self.assertIsNone(cube.pointing_geometry()[1])

    def test_alignment_whistle_starts_and_stops_on_the_pc(self):
        link = Mock(spec=UdpLink, seq=42, n_rx=0, n_tx=0, connected=True)
        link.poll.return_value = []
        w = MainWindow(link, environment=1)
        self.addCleanup(w.close)
        link.send_frame.assert_any_call(P.tc_alignment_buzzer, False)

        sound = w.alignment_tone
        with (
            patch.object(sound, 'isPlaying', return_value=False) as playing,
            patch.object(sound, 'play') as play,
            patch.object(sound, 'stop') as stop,
        ):
            def receive(horizontal, vertical, accepted=1):
                vision = P.Vision(1000, 1, accepted, 1, 160, 120,
                                  horizontal, vertical, 40, 100, 10000)
                link.poll.return_value = [('vision', vision)]
                w.tick()

            receive(2, -2)
            play.assert_called_once()
            playing.return_value = True
            receive(1, 1)
            play.assert_called_once()
            receive(-2.01, 0)
            stop.assert_called_once()

            playing.return_value = False
            receive(0, 0)
            self.assertEqual(play.call_count, 2)
            playing.return_value = True
            w.alignment_sound.setChecked(False)
            w.tick()
            self.assertEqual(stop.call_count, 2)

            playing.return_value = False
            receive(0, 0)
            self.assertEqual(play.call_count, 2)
            w.alignment_sound.setChecked(True)
            w.tick()
            self.assertEqual(play.call_count, 3)
            playing.return_value = True
            receive(0, 0, accepted=0)
            self.assertEqual(stop.call_count, 3)

        link.send_frame.assert_any_call(P.tc_alignment_buzzer, False)
        self.assertFalse(any(call.args == (P.tc_alignment_buzzer, True)
                             for call in link.send_frame.call_args_list))

    def test_gimbal_settings_reference_and_display_geometry(self):
        w=self.window
        w.mass.setValue(1.25)
        for field,value in zip(w.com_fields,(2,-3,5)):field.setValue(value)
        w._apply_gimbal()
        ty,_,payload=list(P.Parser().feed(self.link.frames[-1]))[0]
        self.assertEqual(ty,P.SIM_GIMBAL_CFG)
        np_values=struct.unpack('<4f',payload)
        self.assertAlmostEqual(np_values[0],1.25)
        self.assertAlmostEqual(np_values[3],.005,places=7)
        w._capture_rest()
        self.assertEqual(list(P.Parser().feed(self.link.frames[-1]))[0][0],P.SIM_REST)
        data=P.GimbalState(1000,0,(20,0,30),(0,0,30),(20,0,0),(20,20,0),
                           (0,0,0),(0,0,9.80665),(0,0,0),1,9.80665,0,0,0)
        w.on_gimbal(data);w.cube3d.animate()
        self.assertTrue(w.cube3d.has_gimbal)
        relative,planes=w.cube3d.relative_geometry()
        for value,expected in zip(relative,(20,0,0)):self.assertAlmostEqual(value,expected)
        for value,expected in zip(planes,(20,20,0)):self.assertAlmostEqual(value,expected,places=5)
        self.assertIn('+20.00',w.relative_labels[0].text())
        fields=w._gimbal_csv_fields()
        self.assertEqual(len(fields),21)
        self.assertEqual(fields[0],1000)

    def test_webcam_waiting_and_center_button(self):
        import time
        w=self.window
        camera=P.decode_camera(struct.pack('<BBBBB8f',2,5,0,0,2,60,40,0,0,0,0,0,-1)+b'Webcam desligada')
        w.on_camera(camera)
        self.assertTrue(w.center_button.isEnabled())
        self.assertFalse(w.webcam_button.isChecked())
        w.on_state(P.State(2000,1,0,12,0,0,0,0,0,0,0,0,22.2,0,-1))
        w.last_rx=time.monotonic();w.center_button.click();w.tick()
        self.assertFalse(w.track_pending)
        self.assertEqual(list(P.Parser().feed(self.link.frames[-1]))[0][0],P.SIM_CAMERA_CENTER)
        w.fix_target()
        self.assertFalse(w.center_pending)
        self.assertTrue(w.track_pending)


if __name__=='__main__':unittest.main()
