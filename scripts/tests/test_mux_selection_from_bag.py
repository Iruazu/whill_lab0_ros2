"""mux_selection_from_bag.py の再構成を、合成のメッセージの列で確かめる。

ROS・bag は使わない（read_bag 以外は yaml だけ）。priority と timeout は実際の
src/whill_safety/config/twist_mux.yaml から読む（値を二重に持たないため、試験も同じ
yaml を使う。yaml を変えたら試験の期待も変わるので、そのときは試験が気付かせる）。
"""
from pathlib import Path
import sys
import tempfile
import unittest

SCRIPTS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SCRIPTS))
import mux_selection_from_bag as msb  # noqa: E402

INPUTS = msb.load_inputs(msb.DEFAULT_CONFIG)
ZERO = (0.0,) * 6
S = 1_000_000_000  # 1 s [ns]


def tw(lx, az=0.0):
    return (lx, 0.0, 0.0, 0.0, 0.0, az)


def stream(name, t0, t1, hz, twist=ZERO):
    """[t0, t1) 秒に hz で届く入力。"""
    n = round((t1 - t0) * hz)
    return [msb.Msg(round((t0 + k / hz) * S), name, twist) for k in range(n)]


def merged(*streams):
    return sorted((m for s in streams for m in s), key=lambda m: m.t_ns)


def selection_at(segs, t):
    for a, b, sel in segs:
        if a <= t * S < b:
            return sel
    raise AssertionError(f't={t} がどの区間にも無い')


class ConfigTests(unittest.TestCase):
    def test_reads_repo_yaml(self):
        # ADR-0007 の優先度。試験の前提なので、ここで崩れたら下の期待も見直す。
        by = {i.name: i for i in INPUTS}
        self.assertEqual({n: by[n].priority for n in by},
                         {'safety': 100, 'teleop': 50, 'navigation': 10})
        self.assertEqual({by[n].timeout_ns for n in by}, {S // 2})
        self.assertEqual(by['teleop'].topic, '/cmd_vel_teleop')

    def write_yaml(self, text):
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        p = Path(d.name) / 'mux.yaml'
        p.write_text(text)
        return p

    def test_rejects_locks_and_ties(self):
        base = ('twist_mux:\n  ros__parameters:\n    topics:\n'
                '      a: {topic: /a, timeout: 0.5, priority: 10}\n'
                '      b: {topic: /b, timeout: 0.5, priority: %d}\n')
        with self.assertRaises(SystemExit):
            msb.load_inputs(self.write_yaml(base % 10))
        with self.assertRaises(SystemExit):
            msb.load_inputs(self.write_yaml(
                base % 20 + '    locks:\n      e: {topic: /e, timeout: 0.0, priority: 255}\n'))
        self.assertEqual(len(msb.load_inputs(self.write_yaml(base % 20))), 2)


class ReconstructTests(unittest.TestCase):
    def test_priority_override(self):
        # nav が 10 Hz で走っている間に safety が 20 Hz で出る。safety の間は nav を捨てる。
        nav = stream('navigation', 0.0, 4.0, 10, tw(0.3))
        safety = stream('safety', 1.0, 2.0, 20)
        ev = merged(nav, safety)
        pub = msb.reconstruct(INPUTS, ev)
        for m, p in zip(ev, pub):
            if m.name == 'safety':
                self.assertTrue(p)
            elif 1.0 < m.t_ns / S <= 1.95 + 0.5:
                # 最後の safety（1.95 s）から 0.5 s は safety が有効のまま。1.0 s ちょうどの
                # nav は、同時刻の safety より先に届いた扱い（merged の並び）なので通る。
                self.assertFalse(p, m.t_ns / S)
            else:
                self.assertTrue(p, m.t_ns / S)
        segs = msb.segments(INPUTS, ev, 0, 5 * S)
        self.assertEqual([s[2] for s in segs], ['navigation', 'safety', 'navigation', 'none'])
        self.assertEqual(segs[1][:2], (1 * S, round(2.45 * S)))
        # nav の最後は 3.9 s、その 0.5 s 後で none。
        self.assertEqual(segs[2][1], round(4.4 * S))

    def test_teleop_beats_nav_and_loses_to_safety(self):
        nav = stream('navigation', 0.0, 6.0, 10, tw(0.3))
        teleop = stream('teleop', 1.0, 3.0, 20, tw(0.2, 0.1))
        safety = stream('safety', 2.0, 2.5, 20)
        segs = msb.segments(INPUTS, merged(nav, teleop, safety), 0, 6 * S)
        self.assertEqual(selection_at(segs, 0.5), 'navigation')
        self.assertEqual(selection_at(segs, 1.5), 'teleop')
        self.assertEqual(selection_at(segs, 2.2), 'safety')
        # safety の最後 2.45 s + 0.5 s = 2.95 s まで safety、その後は teleop（2.95 s に
        # 最後の 1 通）が有効なまま。
        self.assertEqual(selection_at(segs, 2.9), 'safety')
        self.assertEqual(selection_at(segs, 3.2), 'teleop')
        # teleop の最後 2.95 s + 0.5 s を過ぎたら nav に戻る。
        self.assertEqual(selection_at(segs, 3.5), 'navigation')

    def test_timeout_boundary(self):
        # timeout ちょうどはまだ有効（上流は now − stamp > timeout で切れる）。
        safety = [msb.Msg(0, 'safety', ZERO)]
        at_limit = msb.Msg(S // 2, 'navigation', tw(0.3))
        after = msb.Msg(S // 2 + 1, 'navigation', tw(0.3))
        self.assertEqual(msb.reconstruct(INPUTS, safety + [at_limit]), [True, False])
        self.assertEqual(msb.reconstruct(INPUTS, safety + [after]), [True, True])
        segs = msb.segments(INPUTS, safety, 0, S)
        self.assertEqual(segs, [(0, S // 2, 'safety'), (S // 2, S, 'none')])

    def test_release_sends_last_zero_then_nav_resumes(self):
        # PS5 は L1 を離すとゼロを 1 回出して止まる（teleop_joy_launch.py）。
        # ゼロも teleop として通り、0.5 s 後に nav へ戻る。
        teleop = stream('teleop', 0.0, 1.0, 20, tw(0.2)) + [msb.Msg(S, 'teleop', ZERO)]
        nav = stream('navigation', 0.0, 3.0, 10, tw(0.3))
        ev = merged(teleop, nav)
        pub = dict(zip(ev, msb.reconstruct(INPUTS, ev)))
        self.assertTrue(pub[msb.Msg(S, 'teleop', ZERO)])
        nav_pub = [m.t_ns / S for m in ev if m.name == 'navigation' and pub[m]]
        self.assertAlmostEqual(nav_pub[0], 1.6)
        segs = msb.segments(INPUTS, ev, 0, 3 * S)
        self.assertEqual(segs[0][2], 'teleop')
        self.assertEqual(segs[0][1], round(1.5 * S))

    def test_gap_longer_than_timeout(self):
        # nav が 0.7 s 途切れると、その間は none。0.4 s の途切れは nav のまま。
        nav = (stream('navigation', 0.0, 1.0, 10, tw(0.3))
               + stream('navigation', 1.6, 2.0, 10, tw(0.3))
               + stream('navigation', 2.3, 3.0, 10, tw(0.3)))
        segs = msb.segments(INPUTS, nav, 0, 3 * S)
        # 最後の nav（2.9 s）は bag の終わり（3 s）でもまだ有効。
        self.assertEqual([s[2] for s in segs], ['navigation', 'none', 'navigation'])
        self.assertEqual(segs[1][:2], (round(1.4 * S), round(1.6 * S)))
        # 区間は bag 全体を隙間なく覆う。
        self.assertEqual(segs[0][0], 0)
        self.assertEqual(segs[-1][1], 3 * S)
        self.assertTrue(all(a[1] == b[0] for a, b in zip(segs, segs[1:])))

    def test_nothing_before_first_message(self):
        nav = stream('navigation', 1.0, 2.0, 10, tw(0.3))
        segs = msb.segments(INPUTS, nav, 0, 2 * S)
        self.assertEqual(segs[0], (0, S, 'none'))


class ValidationTests(unittest.TestCase):
    @staticmethod
    def mux_output(events, published, delay_ns=100_000):
        return [msb.Msg(m.t_ns + delay_ns, msb.OUTPUT_TOPIC, m.twist)
                for m, p in zip(events, published) if p]

    def test_reconstruction_matches_mux_output(self):
        ev = merged(stream('navigation', 0.0, 4.0, 10, tw(0.3, 0.05)),
                    stream('safety', 1.0, 2.0, 20))
        out = self.mux_output(ev, msb.reconstruct(INPUTS, ev))
        res = msb.analyse(INPUTS, ev, out, 0, 5 * S)
        v = res['validation']
        self.assertEqual(v['cmd_vel_messages'], len(out))
        self.assertEqual(v['disagree'], 0)
        self.assertEqual(v['predicted_but_not_observed'], 0)
        self.assertEqual(v['agree'], len(out))
        # nav は 1.1〜2.4 s の 14 通を捨てる（safety の最後 1.95 s + 0.5 s まで）。
        self.assertEqual(v['observed_source'], {'navigation': 26, 'safety': 20})
        self.assertEqual(res['inputs']['navigation'], {'received': 40, 'predicted_published': 26})

    def test_output_before_input_is_matched(self):
        # 記録器は購読ごとに受けるので、/cmd_vel が入力より先に記録されることがある。
        ev = stream('navigation', 0.0, 1.0, 10, tw(0.3, 0.1))
        out = self.mux_output(ev, [True] * len(ev), delay_ns=-2_000_000)
        res = msb.analyse(INPUTS, ev, out, 0, S)
        self.assertEqual(res['validation']['agree'], len(ev))

    def test_disagreement_and_unmatched_are_counted(self):
        ev = merged(stream('navigation', 0.0, 2.0, 10, tw(0.3)), stream('safety', 0.5, 1.0, 20))
        pub = msb.reconstruct(INPUTS, ev)
        out = self.mux_output(ev, pub)
        # 再構成では捨てたはずの nav が 1 通出ていた（境目の到着時刻のずれの想定）。
        dropped = next(m for m, p in zip(ev, pub) if not p)
        out = sorted(out + [msb.Msg(dropped.t_ns + 100_000, msb.OUTPUT_TOPIC, dropped.twist),
                            msb.Msg(round(1.95 * S), msb.OUTPUT_TOPIC, tw(9.9))],
                     key=lambda m: m.t_ns)
        v = msb.analyse(INPUTS, ev, out, 0, 2 * S)['validation']
        self.assertEqual(v['disagree'], 1)
        self.assertEqual(v['observed_source']['unmatched'], 1)

    def test_same_content_from_two_inputs_is_ambiguous(self):
        # nav が止まるときのゼロと failsafe のゼロは区別できない。
        ev = [msb.Msg(0, 'navigation', ZERO), msb.Msg(1_000_000, 'safety', ZERO)]
        out = [msb.Msg(1_100_000, msb.OUTPUT_TOPIC, ZERO)]
        v = msb.analyse(INPUTS, ev, out, 0, S)['validation']
        self.assertEqual(v['observed_source'], {'ambiguous': 1})

    def test_nonzero_safety_is_counted(self):
        # Layer D の救出の中継（#161）は safety 枠からゼロでない指令が出る。
        ev = stream('safety', 0.0, 0.5, 20, tw(-0.1))
        out = self.mux_output(ev, [True] * len(ev))
        v = msb.analyse(INPUTS, ev, out, 0, S)['validation']
        self.assertEqual(v['nonzero_safety_outputs'], len(ev))

    def test_without_cmd_vel_there_is_no_validation(self):
        ev = stream('navigation', 0.0, 1.0, 10, tw(0.3))
        res = msb.analyse(INPUTS, ev, None, 0, S)
        self.assertIsNone(res['validation'])
        self.assertAlmostEqual(res['selected_seconds']['navigation'], 1.0)


if __name__ == '__main__':
    unittest.main()
