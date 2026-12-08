#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-3-Clause
"""走行 bag から、twist_mux がどの入力（safety / teleop / navigation）を選んでいたかを
時刻ごとに再構成する（#215）。

目的: 方策の出力・人の介入・安全停止を、走行の後で区別する。2026-11-27 の解析は
/cmd_vel_safety のゼロ指令の件数で判断するしかなかった。

なぜ再構成か（観測用のノードを足さない理由）:
  humble の twist_mux（ros-humble-twist-mux 4.3.0）は、選んだ入力の名前をトピックに
  出さない。出すのは /diagnostics の "Twist mux status"（1 Hz）だけで、中身は lock の
  優先度（"current priority"。lock を使っていないので常に 0）と、入力ごとの
  masked / unmasked（timeout 内に届いたか）で、どれが勝ったかではない。1 Hz では
  0.5 s の timeout の切り替わりも追えない。
  一方、twist_mux の判定は入力の到着時刻・timeout・priority だけで決まる（上流
  topic_handle.hpp と twist_mux.cpp の hasPriority）:
    - 入力が届くたびに、その入力の時刻を now に更新する
    - 有効 = now − 最後の到着 ≤ timeout（timeout ≤ 0 は常に有効。到着前も含む）
    - 有効な入力のうち priority が最大のものが勝つ。初期値 0 との strict な比較なので
      priority 0 の入力は勝てない。priority は 0〜255 に丸められる
    - 届いた入力が勝者なら、受け取った Twist をそのまま /cmd_vel に出す。
      勝者でなければ捨てる。どの入力も届かない間は何も出さない
  そこで、drive の bag に 3 つの入力と /cmd_vel が入っていれば、同じ規則で選択を
  再構成でき、さらに /cmd_vel の各メッセージを同じ内容の入力と突き合わせて、再構成が
  実際の出力と合うかを確かめられる。観測ノードを足すと、起動の構成と実機の受け入れを
  増やすうえ、そのノード自身も twist_mux とは別の購読なので、到着時刻のずれは同じ
  ように残る。
  priority と timeout は src/whill_safety/config/twist_mux.yaml を読む（値を二重に
  持たない）。記録したときと設定が違う bag には、そのときの yaml を --config で渡す。
  使った yaml の sha256 を summary.json に残す。

再構成の限界:
  - 到着時刻は記録器（ros2 bag record）が受け取った時刻で、twist_mux の受け取りとは
    別の購読。2026-11-27 の bag では /cmd_vel が入力の 0.1 ms ほど後に記録されていた。
    0.5 s の境目ちょうど（ms 以下の差）で切れる入力は、どちらにも転び得る。
    /cmd_vel との突き合わせで不一致として数える
  - 記録器が入力トピックを発見する前（起動直後や、走行中に初めて出た publisher の
    最初の数通）は記録されない。bag に無い入力と 0 件の入力は「何も出していない」と
    みなし、summary の missing_topics に挙げる（topic_counts で、無い＝null と 0 件を
    見分けられる）。/cmd_vel が無いか 0 件なら突き合わせはしない（validation が null）
  - lock（twist_mux.yaml の locks）は扱わない。使っていないので、書かれていたら止まる
  - safety 枠の中身は failsafe_node の出力で、Layer D の救出の中継（#161、
    layer_d_rescue_enabled）では teleop の指令がそのまま /cmd_vel_safety に来る。
    これは safety として数え、ゼロでない safety の出力の件数を別に出す
  - selected は「その時刻に届けば通る入力」で、何も出していない勝者もあり得る。
    failsafe の最後のゼロの後や、PS5 の L1 を離した後の 0.5 s は、safety / teleop が
    選ばれたまま /cmd_vel には何も出ない。segments.csv の published・observed の件数で
    見分ける
  - 突き合わせで同じ内容の候補が複数の入力にある（nav が止まるときのゼロと failsafe の
    ゼロなど）ときは、再構成で勝者だった候補を選ぶ。これは再構成の結果を使って出所を
    決めるので一部循環しており、ambiguous_agree は再構成の裏付けにならない。そのため
    agree / disagree とは別に数え、一致率（agree_rate）は出所が 1 つに決まった出力だけで
    出す

出力（--out の下、bag ごと）:
  <bag>_segments.csv  時刻の区間ごとの選択（start_s,end_s,duration_s,selected,
                      published,observed）。selected は入力の名前か none（どの入力も
                      有効でない）。published は区間の中で再構成が /cmd_vel に出した
                      はずの入力の件数、observed は記録された /cmd_vel の件数（/cmd_vel が
                      無い bag では空）。時刻は bag の開始からの秒。区間は bag の始めから
                      終わりまでを隙間なく覆う。/cmd_vel は入力の 0.1 ms ほど後に記録
                      されるので、区間の境目の直前の入力の出力は次の区間で数えられることがある
  <bag>_cmd_vel.csv   /cmd_vel の各メッセージの出所。observed は同じ内容の入力との
                      突き合わせ（ambiguous / unmatched もある）、predicted_winner は
                      再構成でその入力が勝者だったか
  summary.json        bag ごとの件数・選択ごとの時間・一致の件数と一致率・欠けたトピック・
                      使った twist_mux.yaml とその sha256

例:
  source /opt/ros/humble/setup.bash
  python3 scripts/mux_selection_from_bag.py ~/bags/2026-11-27-m8-drive/drive0*_* \\
      --out /tmp/mux_selection
  # 記録時の設定を使う（設定を変えた後に古い bag を解析するとき）
  git show <commit>:src/whill_safety/config/twist_mux.yaml > /tmp/twist_mux_old.yaml
  python3 scripts/mux_selection_from_bag.py <bag> --config /tmp/twist_mux_old.yaml --out <dir>

bag は読むだけ。計算の部分は ROS なしで動き、bag を読む関数だけが rosbag2_py を中で
import する（scripts/tests/test_mux_selection_from_bag.py が合成の列で確かめる）。
"""
import argparse
import bisect
import csv
from dataclasses import dataclass
import hashlib
import json
from pathlib import Path
import sys

import yaml

REPO_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_CONFIG = REPO_ROOT / 'src' / 'whill_safety' / 'config' / 'twist_mux.yaml'
OUTPUT_TOPIC = '/cmd_vel'
# 再構成には使わないが、受け入れ基準（#215）で bag に入っているべきトピック。smoother
# の後の、車体に届いた指令。欠けていれば missing_topics に挙げる。
DOWNSTREAM_TOPIC = '/whill/controller/cmd_vel'
NONE = 'none'
# パラメータの yaml のノード名として受け付けるもの。ros2 の params ファイルは、ノード名の
# 前の / の有無と、全ノードに当てる /** のどれでも同じに読む。
NODE_KEYS = ('twist_mux', '/twist_mux', '/**')
# /cmd_vel と入力の突き合わせの窓 [s]。入力の記録時刻が /cmd_vel より前に最大
# INPUT_LEAD_S、後に最大 INPUT_LAG_S までを候補にする。twist_mux は受け取ったコール
# バックの中で出すので、記録器での差は 11-27 の bag で 0.1 ms ほど。記録器は購読ごとに
# 別に受けるので、/cmd_vel が入力より先に記録されることもあり得る（LAG）。前後とも
# 20 Hz の周期（50 ms）より十分短くして、1 つ前・後の同じ内容（failsafe の連続した
# ゼロ）を拾わないようにする。
INPUT_LEAD_S = 0.02
INPUT_LAG_S = 0.01


@dataclass(frozen=True)
class Input:
    name: str
    topic: str
    timeout_ns: int
    priority: int


@dataclass(frozen=True)
class Msg:
    t_ns: int
    name: str          # 入力の名前（Input.name）。/cmd_vel なら OUTPUT_TOPIC
    twist: tuple       # (lx, ly, lz, ax, ay, az)


def load_inputs(path: str | Path) -> list[Input]:
    """twist_mux.yaml から入力の一覧を読む。twist_mux と同じ解釈で priority を丸める。"""
    with open(path) as f:
        doc = yaml.safe_load(f)
    params = None
    for key in NODE_KEYS:
        node = doc.get(key) if isinstance(doc, dict) else None
        if isinstance(node, dict) and isinstance(node.get('ros__parameters'), dict):
            params = node['ros__parameters']
            break
    if params is None:
        sys.exit(f'{path}: {" / ".join(NODE_KEYS)} の ros__parameters が無い')
    topics = params.get('topics')
    if not isinstance(topics, dict) or not topics:
        # 入力が無いと、全区間が none になって「何も選ばれていない」と誤って読める。
        sys.exit(f'{path}: ros__parameters.topics が無いか空')
    if params.get('locks'):
        # lock の再構成には lock のトピックの記録と、その時の lock 優先度が要る。
        # 使っていないので、書かれたら黙って無視せずに止める。
        sys.exit(f'{path}: locks は扱わない（#215 の再構成は入力と timeout・priority だけ）')
    inputs = []
    for name, spec in topics.items():
        # 上流の既定値で補わない。既定に頼った設定は、記録時の挙動を yaml から確かめられない。
        lacking = [k for k in ('topic', 'timeout', 'priority')
                   if not isinstance(spec, dict) or spec.get(k) is None]
        if lacking:
            sys.exit(f'{path}: topics.{name} に {", ".join(lacking)} が無い')
        prio = max(0, min(255, int(spec['priority'])))
        inputs.append(Input(name, spec['topic'], round(float(spec['timeout']) * 1e9), prio))
    prios = [i.priority for i in inputs]
    if len(set(prios)) != len(prios):
        # 同じ priority の勝ち負けは twist_mux の内部の並び順で決まり、bag からは
        # 決められない。
        sys.exit(f'{path}: 同じ priority の入力がある（{prios}）。どちらが勝つかを再構成できない')
    return inputs


class Mux:
    """twist_mux の判定（lock なし）。時刻は ns の整数で、到着の順に feed する。"""

    def __init__(self, inputs: list[Input]):
        self.inputs = inputs
        self.stamp: dict[str, int | None] = {i.name: None for i in inputs}

    def active(self, inp: Input, now_ns: int) -> bool:
        if inp.timeout_ns <= 0:
            return True
        last = self.stamp[inp.name]
        return last is not None and now_ns - last <= inp.timeout_ns

    def winner(self, now_ns: int) -> str:
        best, best_prio = NONE, 0
        for inp in self.inputs:
            if self.active(inp, now_ns) and best_prio < inp.priority:
                best, best_prio = inp.name, inp.priority
        return best

    def feed(self, msg: Msg) -> bool:
        """入力を 1 通受け取る。/cmd_vel に出すなら True。"""
        self.stamp[msg.name] = msg.t_ns
        return self.winner(msg.t_ns) == msg.name


def reconstruct(inputs: list[Input], events: list[Msg]) -> list[bool]:
    """入力の各メッセージ（時刻順）が /cmd_vel に出されたはずか。"""
    mux = Mux(inputs)
    return [mux.feed(m) for m in events]


def segments(inputs: list[Input], events: list[Msg], start_ns: int,
             end_ns: int) -> list[tuple[int, int, str]]:
    """[start_ns, end_ns) を、選択が一定の区間 (始め, 終わり, 名前) に分ける。

    選択が変わり得るのは、入力が届いた時刻と、最後の到着から timeout が過ぎた時刻
    だけ。その境目で区切り、区間の中ほどで判定する（timeout ちょうどの時刻はまだ
    有効という境目の扱いを、区間の端で迷わないため）。
    """
    cuts = {start_ns, end_ns}
    timeout = {i.name: i.timeout_ns for i in inputs}
    for m in events:
        cuts.add(m.t_ns)
        if timeout[m.name] > 0:
            cuts.add(m.t_ns + timeout[m.name])
    cuts = sorted(c for c in cuts if start_ns <= c <= end_ns)
    mux = Mux(inputs)
    out: list[tuple[int, int, str]] = []
    k = 0
    for a, b in zip(cuts, cuts[1:]):
        while k < len(events) and events[k].t_ns <= a:
            mux.stamp[events[k].name] = events[k].t_ns
            k += 1
        sel = mux.winner((a + b) // 2)
        if out and out[-1][2] == sel and out[-1][1] == a:
            out[-1] = (out[-1][0], b, sel)
        else:
            out.append((a, b, sel))
    return out


def attribute(events: list[Msg], outputs: list[Msg], published: list[bool],
              lead_s: float = INPUT_LEAD_S,
              lag_s: float = INPUT_LAG_S) -> list[tuple[str, int | None, bool]]:
    """/cmd_vel の各メッセージを、同じ内容で時刻の近い入力のメッセージに対応させる。

    返り値は出力ごとの (出所, events の添字, ambiguous か)。出所は入力の名前か、該当の
    無い unmatched（ambiguous のときも、選んだ候補の入力の名前を返す）。twist_mux は
    受け取った Twist をそのまま出すので、内容は完全一致で比べる。入力の 1 通は 1 つの
    出力にだけ対応させる（failsafe のゼロは毎回同じ内容なので、時刻の近い順に取る）。
    候補が複数の入力にまたがるときは、再構成で勝者だった候補を優先する（一部循環。
    冒頭の「再構成の限界」）。
    """
    times = [m.t_ns for m in events]
    used: set[int] = set()
    res: list[tuple[str, int | None, bool]] = []
    for out in outputs:
        lo = bisect.bisect_left(times, out.t_ns - round(lead_s * 1e9))
        hi = bisect.bisect_right(times, out.t_ns + round(lag_s * 1e9))
        cands = [k for k in range(lo, hi)
                 if k not in used and events[k].twist == out.twist]
        if not cands:
            res.append(('unmatched', None, False))
            continue
        ambiguous = len({events[j].name for j in cands}) > 1
        if ambiguous and any(published[j] for j in cands):
            cands = [j for j in cands if published[j]]
        # 入力 → 出力の順が普通なので、出力より前で最も近いものを優先する。
        k = min(cands, key=lambda j: (events[j].t_ns > out.t_ns, abs(out.t_ns - events[j].t_ns)))
        used.add(k)
        res.append((events[k].name, k, ambiguous))
    return res


def analyse(inputs: list[Input], events: list[Msg], outputs: list[Msg] | None,
            start_ns: int, end_ns: int) -> dict:
    """1 本の bag の結果。outputs が None なら /cmd_vel が無いか 0 件。"""
    published = reconstruct(inputs, events)
    segs = segments(inputs, events, start_ns, end_ns)
    names = [i.name for i in inputs]
    per_input = {}
    for n in names:
        idx = [k for k, m in enumerate(events) if m.name == n]
        per_input[n] = {'received': len(idx),
                        'predicted_published': sum(published[k] for k in idx)}
    seconds = {n: 0.0 for n in names + [NONE]}
    for a, b, sel in segs:
        seconds[sel] += (b - a) / 1e9
    pub_times = [m.t_ns for m, p in zip(events, published) if p]
    out_times = [o.t_ns for o in outputs] if outputs is not None else None

    def count(times, a, b):
        return bisect.bisect_left(times, b) - bisect.bisect_left(times, a)

    rows = [(a, b, sel, count(pub_times, a, b),
             count(out_times, a, b) if out_times is not None else None)
            for a, b, sel in segs]
    res = {
        'duration_s': round((end_ns - start_ns) / 1e9, 3),
        'inputs': per_input,
        'selected_seconds': {k: round(v, 3) for k, v in seconds.items()},
        'switches': max(0, len(segs) - 1),
        'segments': rows,
    }
    if outputs is None:
        res['validation'] = None
        return res
    attr = attribute(events, outputs, published)
    observed: dict[str, int] = {}
    tally = {'agree': 0, 'disagree': 0, 'ambiguous_agree': 0, 'ambiguous_disagree': 0}
    for src, k, amb in attr:
        key = 'ambiguous' if amb else src
        observed[key] = observed.get(key, 0) + 1
        if k is not None:
            tally[('ambiguous_' if amb else '') + ('agree' if published[k] else 'disagree')] += 1
    matched_events = {k for _, k, _ in attr if k is not None}
    missed = sum(1 for k, p in enumerate(published) if p and k not in matched_events)
    # safety 枠でゼロでない指令は、failsafe の救出の中継（teleop 由来）。
    nonzero_safety = sum(1 for (src, _, amb), o in zip(attr, outputs)
                         if src == 'safety' and not amb and any(v != 0.0 for v in o.twist))
    decided = tally['agree'] + tally['disagree']
    res['validation'] = {
        'cmd_vel_messages': len(outputs),
        'observed_source': observed,
        # 出所が 1 つに決まった出力のうち、再構成でも勝者だったもの / 再構成では捨てたもの。
        'agree': tally['agree'],
        'disagree': tally['disagree'],
        # 候補が複数の入力にまたがった出力。勝者を優先して選ぶので一部循環（冒頭）。
        'ambiguous_agree': tally['ambiguous_agree'],
        'ambiguous_disagree': tally['ambiguous_disagree'],
        'agree_rate': round(tally['agree'] / decided, 4) if decided else None,
        # 再構成では出したはずなのに、/cmd_vel に同じ内容が無い入力のメッセージ。
        'predicted_but_not_observed': missed,
        'nonzero_safety_outputs': nonzero_safety,
    }
    res['attribution'] = [(o.t_ns, 'ambiguous' if amb else src,
                           published[k] if k is not None else None, o.twist)
                          for (src, k, amb), o in zip(attr, outputs)]
    return res


def read_bag(path: str, inputs: list[Input]):
    """入力・/cmd_vel を記録時刻の順に読む。トピックの件数（無いトピックは含まない）も返す。"""
    # ROS の import はここだけにする。計算の部分を ROS なしでテストできるようにするため。
    import rosbag2_py
    from geometry_msgs.msg import Twist
    from rclpy.serialization import deserialize_message

    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path, storage_id=''),
           rosbag2_py.ConverterOptions('cdr', 'cdr'))
    meta = r.get_metadata()
    start_ns = meta.starting_time.nanoseconds
    end_ns = start_ns + meta.duration.nanoseconds
    counts = {t.topic_metadata.name: t.message_count for t in meta.topics_with_message_count}
    by_topic = {i.topic: i.name for i in inputs}
    wanted = [t for t in [*by_topic, OUTPUT_TOPIC] if counts.get(t, 0) > 0]
    events, outputs = [], []
    if wanted:
        r.set_filter(rosbag2_py.StorageFilter(topics=wanted))
        while r.has_next():
            topic, data, t = r.read_next()
            m = deserialize_message(data, Twist)
            tw = (m.linear.x, m.linear.y, m.linear.z, m.angular.x, m.angular.y, m.angular.z)
            if topic == OUTPUT_TOPIC:
                outputs.append(Msg(t, OUTPUT_TOPIC, tw))
            else:
                events.append(Msg(t, by_topic[topic], tw))
    # mcap は記録時刻の順に読めるが、チャンクの境目での前後を避けるため並べ直す。
    events.sort(key=lambda m: m.t_ns)
    outputs.sort(key=lambda m: m.t_ns)
    return events, outputs, counts, start_ns, end_ns


def process_bag(bag: str, inputs: list[Input]) -> tuple[dict, dict, int]:
    """1 本の bag を読んで解析する。(analyse の結果, summary の項目, 開始時刻) を返す。"""
    events, outputs, counts, start_ns, end_ns = read_bag(bag, inputs)
    expected = [i.topic for i in inputs] + [OUTPUT_TOPIC, DOWNSTREAM_TOPIC]
    # 0 件も欠けとして挙げる。記録器が購読していても、届いていなければ再構成には使えない。
    missing = [t for t in expected if counts.get(t, 0) == 0]
    res = analyse(inputs, events, outputs if counts.get(OUTPUT_TOPIC, 0) > 0 else None,
                  start_ns, end_ns)
    entry = {k: v for k, v in res.items() if k not in ('segments', 'attribution')}
    entry.update({'start_ns': start_ns, 'missing_topics': missing,
                  'topic_counts': {t: counts.get(t) for t in expected}})
    return res, entry, start_ns


def write_outputs(out_dir: Path, name: str, res: dict, start_ns: int) -> None:
    def rel(t):
        return f'{(t - start_ns) / 1e9:.4f}'

    with open(out_dir / f'{name}_segments.csv', 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['start_s', 'end_s', 'duration_s', 'selected', 'published', 'observed'])
        for a, b, sel, pub, obs in res['segments']:
            w.writerow([rel(a), rel(b), f'{(b - a) / 1e9:.4f}', sel, pub,
                        '' if obs is None else obs])
    if res.get('attribution') is not None:
        with open(out_dir / f'{name}_cmd_vel.csv', 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['t_s', 'observed', 'predicted_winner', 'linear_x', 'angular_z'])
            for t, src, pred, tw in res['attribution']:
                w.writerow([rel(t), src, '' if pred is None else int(pred), tw[0], tw[5]])


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bags', nargs='+', help='drive の bag のディレクトリ（読むだけ）')
    ap.add_argument('--config', default=str(DEFAULT_CONFIG),
                    help='twist_mux.yaml（既定はリポジトリの現行。記録時と違うなら渡す）')
    ap.add_argument('--out', required=True, help='CSV と summary.json の出力先')
    a = ap.parse_args()

    inputs = load_inputs(a.config)
    out_dir = Path(a.out)
    out_dir.mkdir(parents=True, exist_ok=True)
    summary = {'config': str(a.config),
               'config_sha256': hashlib.sha256(Path(a.config).read_bytes()).hexdigest(),
               'inputs': [vars(i) for i in inputs], 'bags': {}}
    for bag in a.bags:
        name = Path(bag.rstrip('/')).name
        res, entry, start_ns = process_bag(bag, inputs)
        write_outputs(out_dir, name, res, start_ns)
        summary['bags'][name] = entry
        print(json.dumps({name: entry}, indent=1, ensure_ascii=False))
    with open(out_dir / 'summary.json', 'w') as f:
        json.dump(summary, f, indent=1, ensure_ascii=False)


if __name__ == '__main__':
    main()
