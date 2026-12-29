#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Rd-03_V2 场景分析：存在/驻留、区域入侵、越线计数、靠近/远离趋势、活跃度。

只依赖标准库，方便单测和离线回放；GUI 只负责展示 state 和 events。
"""

from collections import deque
from dataclasses import dataclass, field
import math
import statistics


@dataclass
class Event:
    t: float
    kind: str
    text: str


@dataclass
class State:
    sample_t: float = 0.0
    distance_cm: int = 0
    filtered_cm: float = 0.0
    present: bool = False
    dwell_s: float = 0.0
    absent_s: float = 0.0
    slope_cms: float = 0.0
    trend: str = "—"
    active: bool = False
    in_zone: bool = False
    zone_entries: int = 0
    zone_exits: int = 0
    cross_in: int = 0
    cross_out: int = 0
    episodes: int = 0
    max_dwell_s: float = 0.0
    avg_cm: float = 0.0
    min_cm: int = 0
    max_cm: int = 0
    jump: bool = False


class RadarAnalytics:
    """把 distance 采样流转换成人能看懂的场景状态。"""

    def __init__(
        self,
        zone_lo_cm: int = 40,
        zone_hi_cm: int = 250,
        line_cm: int = 150,
        line_hyst_cm: int = 15,
        trend_window_s: float = 3.0,
        trend_slope_cms: float = 12.0,
        enter_n: int = 2,
        exit_n: int = 3,
        median_n: int = 3,
        jump_cm: int = 60,
        active_std_cm: float = 8.0,
        history_s: float = 10.0,
    ):
        self.zone_lo_cm = zone_lo_cm
        self.zone_hi_cm = zone_hi_cm
        self.line_cm = line_cm
        self.line_hyst_cm = line_hyst_cm
        self.trend_window_s = trend_window_s
        self.trend_slope_cms = trend_slope_cms
        self.enter_n = enter_n
        self.exit_n = exit_n
        self.median_n = median_n
        self.jump_cm = jump_cm
        self.active_std_cm = active_std_cm

        self.state = State()
        self.events: deque = deque(maxlen=200)
        self._median = deque(maxlen=median_n)
        self._history = deque(maxlen=600)   # (t, filtered_cm)
        self._above = False
        self._present_run = 0
        self._absent_run = 0
        self._episode_t0 = None
        self._episode_samples = []
        self._dist_window = deque(maxlen=200)
        self._last_trend = "—"
        self._last_seen_t = None

    # ---------- 输入 ----------
    def reset(self):
        self.__init__(
            zone_lo_cm=self.zone_lo_cm, zone_hi_cm=self.zone_hi_cm,
            line_cm=self.line_cm, line_hyst_cm=self.line_hyst_cm,
            trend_window_s=self.trend_window_s, trend_slope_cms=self.trend_slope_cms,
            enter_n=self.enter_n, exit_n=self.exit_n, median_n=self.median_n,
            jump_cm=self.jump_cm, active_std_cm=self.active_std_cm,
        )

    def feed(self, t: float, cm: int):
        """喂一个距离采样（cm，0=无人），返回本次产生的事件列表。"""
        out = []
        st = self.state
        st.sample_t = t
        st.distance_cm = cm
        prev_filtered = st.filtered_cm

        if cm > 0:
            self._median.append(cm)
            filtered = statistics.median(self._median)
        else:
            filtered = 0.0
        st.filtered_cm = filtered

        # ---- 跳变检测 ----
        st.jump = False
        if prev_filtered > 0 and filtered > 0 and abs(filtered - prev_filtered) > self.jump_cm:
            st.jump = True
            out.append(Event(t, "jump", f"距离跳变 {prev_filtered:.0f} → {filtered:.0f} cm"))

        # ---- 存在状态机（带滞回） ----
        if cm > 0:
            self._present_run += 1
            self._absent_run = 0
        else:
            self._absent_run += 1
            self._present_run = 0

        if not st.present and self._present_run >= self.enter_n:
            st.present = True
            st.episodes += 1
            self._episode_t0 = t
            self._episode_samples = []
            out.append(Event(t, "presence_enter", "检测到目标"))
        elif st.present and self._absent_run >= self.exit_n:
            st.present = False
            dwell = (t - self._episode_t0) if self._episode_t0 else st.dwell_s
            st.max_dwell_s = max(st.max_dwell_s, dwell)
            self._episode_t0 = None
            out.append(Event(t, "presence_exit", f"目标消失（驻留 {dwell:.1f} s）"))

        if st.present:
            st.dwell_s = (t - self._episode_t0) if self._episode_t0 else 0.0
            st.absent_s = 0.0
            self._last_seen_t = t
            if filtered > 0:
                self._episode_samples.append(filtered)
        else:
            st.dwell_s = 0.0
            st.absent_s = (t - self._last_seen_t) if self._last_seen_t else 0.0

        # ---- 距离统计（本次/全局） ----
        if filtered > 0:
            self._dist_window.append(filtered)
            st.avg_cm = sum(self._dist_window) / len(self._dist_window)
            st.min_cm = int(min(self._dist_window))
            st.max_cm = int(max(self._dist_window))

        # ---- 趋势（滑动窗口线性回归） ----
        self._history.append((t, filtered))
        while self._history and self._history[0][0] < t - self.trend_window_s:
            self._history.popleft()
        st.slope_cms = self._slope()
        trend = "—"
        if st.present and len(self._history) >= 4:
            if st.slope_cms <= -self.trend_slope_cms:
                trend = "靠近"
            elif st.slope_cms >= self.trend_slope_cms:
                trend = "远离"
            else:
                trend = "静止"
        st.trend = trend
        if trend != self._last_trend and trend in ("靠近", "远离"):
            self._last_trend = trend
            out.append(Event(t, "trend", f"趋势: {trend}（{st.slope_cms:+.0f} cm/s）"))
        elif trend == "静止" and self._last_trend not in ("静止", "—"):
            self._last_trend = "静止"
            out.append(Event(t, "trend", "趋势: 静止"))
        elif trend == "—":
            self._last_trend = "—"

        # ---- 活跃度（近 1.5 s 距离波动） ----
        recent = [v for (tt, v) in self._history if tt >= t - 1.5 and v > 0]
        st.active = len(recent) >= 3 and statistics.pstdev(recent) >= self.active_std_cm

        # ---- 区域入侵 ----
        in_zone = st.present and self.zone_lo_cm <= filtered <= self.zone_hi_cm
        if in_zone and not st.in_zone:
            st.zone_entries += 1
            out.append(Event(t, "zone_enter", f"进入区域 {self.zone_lo_cm}–{self.zone_hi_cm} cm"))
        elif not in_zone and st.in_zone:
            st.zone_exits += 1
            out.append(Event(t, "zone_exit", "离开区域"))
        st.in_zone = in_zone

        # ---- 越线计数（滞回） ----
        if filtered > 0 and st.present:
            hi = self.line_cm + self.line_hyst_cm
            lo = self.line_cm - self.line_hyst_cm
            if not self._above and filtered > hi:
                self._above = True
                st.cross_in += 1
                out.append(Event(t, "cross_in", f"越过 {self.line_cm} cm 线（向远）"))
            elif self._above and filtered < lo:
                self._above = False
                st.cross_out += 1
                out.append(Event(t, "cross_out", f"越过 {self.line_cm} cm 线（向近）"))

        for e in out:
            self.events.append(e)
        return out

    def _slope(self) -> float:
        pts = [(t, v) for (t, v) in self._history if v > 0]
        if len(pts) < 4:
            return 0.0
        t0 = pts[0][0]
        xs = [t - t0 for t, _ in pts]
        ys = [v for _, v in pts]
        n = len(pts)
        mx = sum(xs) / n
        my = sum(ys) / n
        den = sum((x - mx) ** 2 for x in xs)
        if den == 0:
            return 0.0
        num = sum((x - mx) * (y - my) for x, y in zip(xs, ys))
        return num / den


if __name__ == "__main__":
    # 离线自测：模拟“无人 → 进入 250cm → 靠近到 80cm → 停留 → 离开”
    a = RadarAnalytics()
    t = 0.0
    seq = [0, 0, 0, 0]
    seq += [250] * 4 + [230] * 4 + [200] * 4 + [170] * 4 + [140] * 4 + [110] * 4 + [90] * 4
    seq += [90, 91, 90, 89, 90, 91, 90, 90] * 4
    seq += [120, 150, 180, 210, 240, 260, 280] * 2
    seq += [0, 0, 0, 0, 0]
    for v in seq:
        evs = a.feed(t, v)
        for e in evs:
            print(f"[{t:5.1f}s] {e.kind:14s} {e.text}")
        t += 0.16
    st = a.state
    print("state:", st)
