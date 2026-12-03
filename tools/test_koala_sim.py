"""Unit tests for the virtual Koala controller (python3 -m unittest discover -s tools)."""

import unittest

from koala_sim import KoalaSim, US_NUMBER


class KoalaSimTest(unittest.TestCase):
    def setUp(self):
        self.sim = KoalaSim()

    def test_firmware_reply_is_seven_bytes_with_newline(self):
        # koala_get_firmware_version_revision() reads exactly 7 raw bytes
        reply = self.sim.handle("B") + "\n"
        self.assertEqual(len(reply), 7)
        self.assertEqual(reply[:4], "b,A,")

    def test_speed_is_stored_and_read_back(self):
        self.assertEqual(self.sim.handle("D,100,-50"), "d")
        self.assertEqual(self.sim.handle("E"), "e,100,-50")

    def test_us_sensors_give_nine_values_and_honour_mask(self):
        values = self.sim.handle("G")[2:].split(",")
        self.assertEqual(len(values), US_NUMBER)
        self.sim.handle("C,0,0")
        self.assertEqual(self.sim.handle("G"), "g," + ",".join(["2000"] * US_NUMBER))

    def test_robot_moves_closer_to_obstacles(self):
        front = int(self.sim.handle("G").split(",")[4])
        self.sim.handle("D,400,400")
        for _ in range(20):
            self.sim.handle("P")
        self.assertLess(int(self.sim.handle("G").split(",")[4]), front)

    def test_vector_sensors_have_thirty_values(self):
        self.assertEqual(len(self.sim.handle("M").split(",")), 31)
        self.assertEqual(len(self.sim.handle("N").split(",")), 31)

    def test_acknowledged_commands(self):
        for cmd, ack in [("A,0", "a"), ("H,1,2,3", "h"), ("I,0,0", "i"),
                         ("J,1,2,3,4,5,6", "j"), ("S,0,1,0,1,0", "s"), ("Z", "z")]:
            self.assertEqual(self.sim.handle(cmd), ack)

    def test_auto_mode_pushes_enabled_sensors(self):
        self.sim.handle("A,5")  # US + position
        kinds = [line[0] for line in self.sim.auto_lines()]
        self.assertEqual(kinds, ["g", "p"])


if __name__ == "__main__":
    unittest.main()
