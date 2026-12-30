#!/usr/bin/env python3
import sys, unittest
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'tools'))
import leg_level_cal as llc

def sample(group, side, seq, raw, vel_raw=2048, tq_raw=2048, status=0, lat=1500, t_us=0):
    return {'group': group, 'side': side, 'seq': seq, 't_us': t_us, 'raw': raw,
            'vel_raw': vel_raw, 'tq_raw': tq_raw, 'status': status, 'tmos': 25,
            'trotor': 26, 'lat_us': lat, 'pos_rad': llc.raw_to_rad(raw),
            'vel_radps': llc.vel_to_radps(vel_raw), 'torque_nm': llc.tq_to_nm(tq_raw)}

def make_dataset(groups=3, seconds=2.0, hz=50, left=34000, right=30000, jitter=3,
                 vel_raw=2048, status=0, group_delta=(0, 0, 0)):
    out = []
    per = int(round(hz * seconds))
    for g in range(1, groups + 1):
        for i in range(per):
            out.append(sample(g, 'L', (g - 1) * per + i + 1, left + group_delta[g - 1] + (i % 7) - jitter,
                              vel_raw=vel_raw, status=status, t_us=g * 1000000 + i * 20000))
            out.append(sample(g, 'R', (g - 1) * per + i + 1, right + group_delta[g - 1] + (i % 5) - 2,
                              vel_raw=vel_raw, status=status, t_us=g * 1000000 + i * 20000 + 10000))
    return out

class T(unittest.TestCase):
    def test_convert(self):
        self.assertAlmostEqual(llc.raw_to_rad(32768), 0.0, places=3)
        self.assertAlmostEqual(llc.raw_to_rad(65535), 12.5, places=2)
        self.assertAlmostEqual(llc.raw_to_rad(0), -12.5, places=2)
        self.assertAlmostEqual(llc.tq_to_nm(4095), 28.0, places=2)
        self.assertEqual(llc.round_half_up(34000.5), 34001)
        self.assertEqual(llc.round_half_up(33999.4), 33999)

    def test_parse_line(self):
        line = 'LLC,12,L,123456,34001,2048,2050,0,25,26,1500'
        s = llc.parse_llc_line(line)
        self.assertIsNotNone(s)
        self.assertEqual(s['seq'], 12); self.assertEqual(s['side'], 'L')
        self.assertEqual(s['raw'], 34001); self.assertEqual(s['status'], 0)
        self.assertIsNone(llc.parse_llc_line('LLC,x'))
        self.assertIsNone(llc.parse_llc_line('LLC,1,Z,1,1,1,1,0,25,26,1'))
        sta = llc.parse_sta_line('#STA,1000,10,10,0,9,9,0,0,0,19,0,0,0,100')
        self.assertEqual(sta['q_left'], 10); self.assertEqual(sta['other_tx'], 0)

    def test_pass(self):
        data = make_dataset()
        a = llc.analyze_groups(data, 3, 2.0)
        self.assertTrue(a['overall']['pass'], a)
        self.assertEqual(a['home_left_raw'], 34000)
        self.assertEqual(a['home_right_raw'], 30000)
        g = a['groups'][0]
        self.assertAlmostEqual(g['left']['rate_hz'], 50.0, places=3)
        self.assertEqual(g['left']['n'], 100)
        self.assertEqual(g['left']['status_set'], [0])
        self.assertEqual(g['left']['raw_ptp'], 6)
        self.assertLess(a['overall']['between_group_median_diff_counts']['left'], 23)

    def test_low_rate(self):
        data = make_dataset(hz=20)
        a = llc.analyze_groups(data, 3, 2.0)
        self.assertFalse(a['overall']['pass'])
        self.assertIsNone(a['home_left_raw'])

    def test_moving_velocity(self):
        # vel_raw 2100 -> (2*2100/4095-1)*10 = +0.256 rad/s
        data = make_dataset(vel_raw=2100)
        a = llc.analyze_groups(data, 3, 2.0)
        self.assertFalse(a['overall']['pass'])
        self.assertFalse(a['groups'][0]['checks']['left_vel_ok'])

    def test_status_enabled(self):
        data = make_dataset(status=1)
        a = llc.analyze_groups(data, 3, 2.0)
        self.assertFalse(a['overall']['pass'])
        self.assertFalse(a['groups'][0]['checks']['right_status_disabled'])

    def test_group_ptp(self):
        data = make_dataset()
        data[0]['raw'] += 40
        a = llc.analyze_groups(data, 3, 2.0)
        self.assertFalse(a['groups'][0]['checks']['left_ptp_ok'])
        self.assertFalse(a['overall']['pass'])

    def test_between_median_diff(self):
        data = make_dataset(group_delta=(0, 30, 0))
        a = llc.analyze_groups(data, 3, 2.0)
        self.assertEqual(a['overall']['between_group_median_diff_counts']['left'], 30)
        self.assertFalse(a['overall']['between_group_ok'])
        self.assertFalse(a['overall']['pass'])

if __name__ == '__main__':
    unittest.main()
