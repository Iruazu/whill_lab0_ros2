"""mux_selection_from_bag.py の再構成を、合成のメッセージの列で確かめる。

計算の試験は ROS・bag を使わない（yaml だけ）。ReadBagTests だけが小さな bag を作って
read_bag を通し、rosbag2_py が import できない環境では飛ばす。priority と timeout は
実際の src/whill_safety/config/twist_mux.yaml から読む（値を二重に持たないため、試験も
同じ yaml を使う。yaml を変えたら試験の期待も変わるので、そのときは試験が気付かせる）。
"""
from pathlib import Path
import sys
import tempfile
import unittest

import pytest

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

    def test_node_keys(self):
        # ros2 の params ファイルは twist_mux・/twist_mux・/** のどれでも同じに読む。
        body = ('  ros__parameters:\n    topics:\n'
                '      a: {topic: /a, timeout: 0.5, priority: 10}\n')
        for key in ('twist_mux', '/twist_mux', '/**'):
            with self.subTest(key=key):
                got = msb.load_inputs(self.write_yaml(f"'{key}':\n" + body))
                self.assertEqual([i.topic for i in got], ['/a'])
        with self.assertRaises(SystemExit):
            msb.load_inputs(self.write_yaml('other_node:\n' + body))

    def test_rejects_missing_fields_and_empty_topics(self):
        # 上流の既定値で補わない。
        head = 'twist_mux:\n  ros__parameters:\n    topics:\n'
        for spec in ('{topic: /a, timeout: 0.5}', '{topic: /a, priority: 10}',
                     '{timeout: 0.5, priority: 10}', 'null'):
            with self.subTest(spec=spec):
                with self.assertRaises(SystemExit) as cm:
                    msb.load_inputs(self.write_yaml(head + f'      a: {spec}\n'))
                self.assertIn('topics.a', str(cm.exception.code))
        for tail in ('    topics: {}\n', '    other: 1\n'):
            with self.subTest(tail=tail):
                with self.assertRaises(SystemExit):
                    msb.load_inputs(self.write_yaml('twist_mux:\n  ros__parameters:\n' + tail))

    def test_priority_is_clamped(self):
        # 上流は priority を 0〜255 に丸める。丸めた後に同じなら勝敗を決められない。
        y = ('twist_mux:\n  ros__parameters:\n    topics:\n'
             '      a: {topic: /a, timeout: 0.5, priority: 300}\n'
             '      b: {topic: /b, timeout: 0.5, priority: -5}\n')
        got = {i.name: i.priority for i in msb.load_inputs(self.write_yaml(y))}
        self.assertEqual(got, {'a': 255, 'b': 0})
        with self.assertRaises(SystemExit):
            msb.load_inputs(self.write_yaml(y.replace('-5', '256')))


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

    def test_zero_timeout_is_always_valid(self):
        # 上流は timeout ≤ 0 を「切れない」と扱う。到着の前（stamp が 0）でも有効なので、
        # 一度も届かない高優先の入力が下の入力を全部止める。
        nav = [msb.Msg(S, 'nav', tw(0.3))]
        for timeout in (0, -1):
            with self.subTest(timeout=timeout):
                inputs = [msb.Input('hold', '/h', timeout, 90),
                          msb.Input('nav', '/n', S // 2, 10)]
                self.assertEqual(msb.reconstruct(inputs, nav), [False])
                self.assertEqual(msb.segments(inputs, nav, 0, 2 * S), [(0, 2 * S, 'hold')])

    def test_priority_zero_never_wins(self):
        # 上流は初期値 0 との strict な比較なので、priority 0 の入力は届いても出ない。
        inputs = [msb.Input('zero', '/z', S // 2, 0)]
        ev = [msb.Msg(0, 'zero', tw(0.3))]
        self.assertEqual(msb.reconstruct(inputs, ev), [False])
        self.assertEqual(msb.segments(inputs, ev, 0, S), [(0, S, 'none')])

    def test_simultaneous_inputs_follow_arrival_order(self):
        # 同じ時刻でも、twist_mux はコールバックの順に判定する。先に届いた nav は
        # safety の時刻が更新される前なので通り、後なら捨てられる。bag の記録順と
        # twist_mux の受け取り順は一致するとは限らない（冒頭の「再構成の限界」）。
        nav, safety = msb.Msg(S, 'navigation', tw(0.3)), msb.Msg(S, 'safety', ZERO)
        self.assertEqual(msb.reconstruct(INPUTS, [nav, safety]), [True, True])
        self.assertEqual(msb.reconstruct(INPUTS, [safety, nav]), [True, False])
        self.assertEqual(selection_at(msb.segments(INPUTS, [nav, safety], 0, 2 * S), 1.2),
                         'safety')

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
        # 曖昧な出力は agree / disagree に混ぜない。
        self.assertEqual((v['agree'], v['disagree'], v['ambiguous_agree']), (0, 0, 1))
        self.assertIsNone(v['agree_rate'])

    def test_ambiguous_prefers_published_candidate(self):
        # 最も近い候補（5 ms の nav のゼロ）は safety が有効なので捨てられたはず。
        # 候補が複数の入力にまたがるときは、勝者だった safety の 0 ms を選ぶ。
        ev = [msb.Msg(0, 'safety', ZERO), msb.Msg(5_000_000, 'navigation', ZERO)]
        out = [msb.Msg(5_100_000, msb.OUTPUT_TOPIC, ZERO)]
        res = msb.analyse(INPUTS, ev, out, 0, S)
        v = res['validation']
        self.assertEqual((v['ambiguous_agree'], v['ambiguous_disagree'], v['disagree']), (1, 0, 0))
        self.assertEqual(res['attribution'][0][1:3], ('ambiguous', True))

    def test_ambiguous_without_published_candidate_is_disagree(self):
        # safety の 0 ms は自分の出力に使われ、残る候補の nav と teleop はどちらも捨てた
        # はずのもの。それでも出ていたら、曖昧な不一致として数える。
        ev = [msb.Msg(0, 'safety', tw(-0.1)), msb.Msg(10_000_000, 'navigation', ZERO),
              msb.Msg(12_000_000, 'teleop', ZERO)]
        out = [msb.Msg(100_000, msb.OUTPUT_TOPIC, tw(-0.1)),
               msb.Msg(12_100_000, msb.OUTPUT_TOPIC, ZERO)]
        v = msb.analyse(INPUTS, ev, out, 0, S)['validation']
        self.assertEqual((v['agree'], v['ambiguous_disagree']), (1, 1))
        self.assertEqual(v['agree_rate'], 1.0)

    def test_match_window_edges(self):
        out = [msb.Msg(S, msb.OUTPUT_TOPIC, tw(0.3))]
        lead, lag = round(msb.INPUT_LEAD_S * S), round(msb.INPUT_LAG_S * S)
        for dt, src in ((-lead, 'navigation'), (-lead - 1, 'unmatched'),
                        (lag, 'navigation'), (lag + 1, 'unmatched')):
            with self.subTest(dt=dt):
                ev = [msb.Msg(S + dt, 'navigation', tw(0.3))]
                got = msb.attribute(ev, out, msb.reconstruct(INPUTS, ev))
                self.assertEqual(got[0][0], src)

    def test_each_input_matches_one_output(self):
        # failsafe のゼロは毎回同じ内容。1 通の入力は 1 つの出力にだけ対応させる。
        ev = stream('safety', 0.0, 0.15, 20)
        out = self.mux_output(ev, [True] * 3)
        v = msb.analyse(INPUTS, ev, out, 0, S)['validation']
        self.assertEqual((v['agree'], v['predicted_but_not_observed']), (3, 0))
        dup = [msb.Msg(100_000, msb.OUTPUT_TOPIC, ZERO), msb.Msg(200_000, msb.OUTPUT_TOPIC, ZERO)]
        got = msb.attribute(ev[:1], dup, [True])
        self.assertEqual([g[0] for g in got], ['safety', 'unmatched'])

    def test_segment_rows_count_published_and_observed(self):
        ev = merged(stream('navigation', 0.0, 4.0, 10, tw(0.3, 0.05)),
                    stream('safety', 1.0, 2.0, 20))
        out = self.mux_output(ev, msb.reconstruct(INPUTS, ev))
        rows = msb.analyse(INPUTS, ev, out, 0, 5 * S)['segments']
        self.assertEqual(sum(r[3] for r in rows), len(out))
        self.assertTrue(all(r[3] == r[4] for r in rows), rows)
        # safety の最後のゼロ（1.95 s）の後、2.45 s までは safety が選ばれたまま何も出ない。
        safety = next(r for r in rows if r[2] == 'safety')
        self.assertEqual(safety[1], round(2.45 * S))
        self.assertFalse([m for m in out if 1.95 * S + 1e6 < m.t_ns < safety[1]])
        self.assertIsNone(msb.analyse(INPUTS, ev, None, 0, 5 * S)['segments'][0][4])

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


class ReadBagTests(unittest.TestCase):
    """小さな bag を作って read_bag と process_bag を通す。rosbag2_py が無ければ飛ばす。"""

    def write_bag(self, topics):
        rosbag2_py = pytest.importorskip('rosbag2_py')
        from geometry_msgs.msg import Twist
        from rclpy.serialization import serialize_message
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        uri = str(Path(d.name) / 'bag')
        w = rosbag2_py.SequentialWriter()
        w.open(rosbag2_py.StorageOptions(uri=uri, storage_id='sqlite3'),
               rosbag2_py.ConverterOptions('cdr', 'cdr'))
        for topic, msgs in topics.items():
            w.create_topic(rosbag2_py.TopicMetadata(
                name=topic, type='geometry_msgs/msg/Twist', serialization_format='cdr'))
            for t_ns, lx in msgs:
                m = Twist()
                m.linear.x = lx
                w.write(topic, serialize_message(m), t_ns)
        del w   # humble の writer は破棄のときに metadata.yaml を書く
        return uri

    def test_missing_and_zero_count_topics(self):
        # teleop と /whill/controller/cmd_vel は無い、nav と /cmd_vel は 0 件。
        uri = self.write_bag({
            '/cmd_vel_safety': [(S + k * 50_000_000, 0.0) for k in range(4)],
            '/cmd_vel_nav': [], '/cmd_vel': []})
        _, entry, _ = msb.process_bag(uri, INPUTS)
        self.assertEqual(entry['missing_topics'],
                         ['/cmd_vel_teleop', '/cmd_vel_nav', '/cmd_vel',
                          '/whill/controller/cmd_vel'])
        # 無い（null）と 0 件は topic_counts で見分けられる。
        self.assertIsNone(entry['topic_counts']['/cmd_vel_teleop'])
        self.assertEqual(entry['topic_counts']['/cmd_vel_nav'], 0)
        self.assertIsNone(entry['validation'])
        self.assertEqual(entry['inputs']['safety']['received'], 4)

    def test_reads_inputs_and_outputs(self):
        # nav 5 通（1.0〜1.4 s）はすべて通り、1.45 s の safety のゼロは記録の /cmd_vel に無い。
        nav = [(S + k * 100_000_000, 0.3) for k in range(5)]
        uri = self.write_bag({
            '/cmd_vel_nav': nav, '/cmd_vel': [(t + 100_000, v) for t, v in nav],
            '/cmd_vel_safety': [(S + 450_000_000, 0.0)],
            '/whill/controller/cmd_vel': [(S, 0.0)]})
        _, entry, start_ns = msb.process_bag(uri, INPUTS)
        self.assertEqual(start_ns, S)
        self.assertEqual(entry['missing_topics'], ['/cmd_vel_teleop'])
        v = entry['validation']
        self.assertEqual((v['agree'], v['disagree'], v['cmd_vel_messages']), (5, 0, 5))
        self.assertEqual(v['predicted_but_not_observed'], 1)


if __name__ == '__main__':
    unittest.main()
