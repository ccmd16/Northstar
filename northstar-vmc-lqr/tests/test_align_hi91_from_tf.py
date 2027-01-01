#!/usr/bin/env python3
"""Host tests for tools/align_hi91_from_tf.py."""
import csv
import math
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "tools" / "align_hi91_from_tf.py"


class AlignHi91FromTfTest(unittest.TestCase):
    def test_recovers_rotation_and_offsets(self) -> None:
        # Ground truth mapping: chassis (+X, +Y, +Z) = (-hi_y, +hi_x, +hi_z) -> [-2, 1, 3]
        # Equivalently: hi_x = +ch_y, hi_y = -ch_x, hi_z = +ch_z
        # Plus roll/pitch Euler offsets: ch_roll = -hi_pitch + 1.2, ch_pitch = +hi_roll - 4.5
        rows = []
        for i in range(120):
            t_s = i * 0.01
            roll_deg = 4.0 * math.sin(2.0 * math.pi * 0.8 * t_s)
            pitch_deg = 6.0 * math.sin(2.0 * math.pi * 0.6 * t_s)
            yaw_deg = 15.0 * math.sin(2.0 * math.pi * 0.4 * t_s)
            wx = 4.0 * 2.0 * math.pi * 0.8 * math.cos(2.0 * math.pi * 0.8 * t_s)
            wy = 6.0 * 2.0 * math.pi * 0.6 * math.cos(2.0 * math.pi * 0.6 * t_s)
            wz = 15.0 * 2.0 * math.pi * 0.4 * math.cos(2.0 * math.pi * 0.4 * t_s)
            # Gravity in chassis frame
            r_rad = math.radians(roll_deg)
            p_rad = math.radians(pitch_deg)
            ax = -math.sin(p_rad)
            ay = math.cos(p_rad) * math.sin(r_rad)
            az = math.cos(p_rad) * math.cos(r_rad)

            hi_gx, hi_gy, hi_gz = wy, -wx, wz
            hi_ax, hi_ay, hi_az = ay, -ax, az
            hi_r = pitch_deg + 4.5
            hi_p = -(roll_deg - 1.2)
            hi_y = yaw_deg

            rows.append({
                "t_ms": 1000 + i * 10,
                "mode": 0,
                "bmi_valid": 1,
                "bmi_r_deg": f"{roll_deg:.3f}",
                "bmi_p_deg": f"{pitch_deg:.3f}",
                "bmi_y_deg": f"{yaw_deg:.3f}",
                "bmi_wx_dps": f"{wx:.3f}",
                "bmi_wy_dps": f"{wy:.3f}",
                "bmi_wz_dps": f"{wz:.3f}",
                "bmi_ax_g": f"{ax:.3f}",
                "bmi_ay_g": f"{ay:.3f}",
                "bmi_az_g": f"{az:.3f}",
                "hi_fresh": 1,
                "hi_frames": i + 1,
                "hi_sms": 2000 + i * 10,
                "hi_rxms": 1000 + i * 10,
                "hi_st": 0,
                "hi_crc_err": 0,
                "hi_r_deg": f"{hi_r:.3f}",
                "hi_p_deg": f"{hi_p:.3f}",
                "hi_y_deg": f"{hi_y:.3f}",
                "hi_gx_dps": f"{hi_gx:.3f}",
                "hi_gy_dps": f"{hi_gy:.3f}",
                "hi_gz_dps": f"{hi_gz:.3f}",
                "hi_ax_g": f"{hi_ax:.3f}",
                "hi_ay_g": f"{hi_ay:.3f}",
                "hi_az_g": f"{hi_az:.3f}",
                "phi_err_deg": "0.0",
                "l_l_mm": 140,
                "l_r_mm": 140,
                "v_mms": 0,
            })

        with tempfile.TemporaryDirectory() as tmp:
            csv_file = Path(tmp) / "IMU0000.CSV"
            with csv_file.open("w", encoding="utf-8", newline="") as f:
                w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
                w.writeheader()
                w.writerows(rows)
            res = subprocess.run(
                [sys.executable, str(SCRIPT), str(csv_file)],
                check=True,
                capture_output=True,
                text=True,
            )
        self.assertIn("Compact map code (like [-2, 1, 3]): [-2, 1, 3]", res.stdout)
        self.assertIn("chassis_roll  = (-1) * hi_pitch + (+1.200 deg)", res.stdout)
        self.assertIn("chassis_pitch = (+1) * hi_roll + (-4.500 deg)", res.stdout)


if __name__ == "__main__":
    unittest.main()
