#!/usr/bin/env python3
"""tf_config_gen — 현재 /tf·/tf_static 를 잠깐 관측해 tf_problem_monitor config 후보를
YAML 로 출력하고 종료하는 일회성 유틸. 출력을 복붙해 필요한 항목만 남겨 쓰면 된다.

  ros2 run w_tf_monitor tf_config_gen.py --ros-args -p duration_sec:=5.0
  ros2 run w_tf_monitor tf_config_gen.py 2>/dev/null > tf_edges.yaml   # 로그 제외 저장

운영 환경에서 실제 tf 를 보려면 그 환경의 미들웨어/도메인에서 실행해야 한다.
"""
import sys

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from tf2_msgs.msg import TFMessage


class Collector(Node):
    def __init__(self):
        super().__init__('tf_config_gen')
        self.duration = float(self.declare_parameter('duration_sec', 5.0).value)
        self.dyn = {}    # edge -> count
        self.sta = {}    # edge -> count
        self.first = {}  # edge -> 첫 수신 ns
        self.last = {}   # edge -> 최근 수신 ns
        self.done = False

        qd = QoSProfile(depth=100)
        qd.reliability = ReliabilityPolicy.RELIABLE
        qd.history = HistoryPolicy.KEEP_LAST
        qd.durability = DurabilityPolicy.VOLATILE
        qs = QoSProfile(depth=100)
        qs.reliability = ReliabilityPolicy.RELIABLE
        qs.history = HistoryPolicy.KEEP_LAST
        qs.durability = DurabilityPolicy.TRANSIENT_LOCAL

        self.create_subscription(TFMessage, '/tf', self.on_dyn, qd)
        self.create_subscription(TFMessage, '/tf_static', self.on_sta, qs)
        self.start = self.get_clock().now().nanoseconds
        self.create_timer(0.1, self.tick)
        self.get_logger().info(f'{self.duration:.1f}s 동안 /tf·/tf_static 관측 중...')

    def on_dyn(self, m):
        now = self.get_clock().now().nanoseconds
        for t in m.transforms:
            e = f'{t.header.frame_id}->{t.child_frame_id}'
            self.dyn[e] = self.dyn.get(e, 0) + 1
            self.first.setdefault(e, now)
            self.last[e] = now

    def on_sta(self, m):
        for t in m.transforms:
            e = f'{t.header.frame_id}->{t.child_frame_id}'
            self.sta[e] = self.sta.get(e, 0) + 1

    def hz(self, e):
        c = self.dyn.get(e, 0)
        d = (self.last.get(e, 0) - self.first.get(e, 0)) / 1e9
        return (c - 1) / d if d > 0 and c > 1 else 0.0

    def tick(self):
        if self.done:
            return
        if (self.get_clock().now().nanoseconds - self.start) / 1e9 >= self.duration:
            self.done = True
            self.emit()
            rclpy.shutdown()

    def emit(self):
        dyn = sorted(self.dyn)
        sta = sorted(self.sta)
        L = []
        L.append('# ===== tf_problem_monitor 설정 후보 (자동 생성) =====')
        L.append('# 필요한 항목만 복붙해서 쓰세요. 일시적 tf(도킹 등)는 빼는 것을 권장.')
        L.append(f'# 관측 {self.duration:.1f}s · 동적 {len(dyn)}개 · 정적 {len(sta)}개')
        L.append('tf_problem_monitor:')
        L.append('  ros__parameters:')
        L.append('    dynamic_tf:')
        L.append('      tracked_edges:')
        for e in dyn:
            L.append(f'        - "{e}"   # ~{self.hz(e):.1f} Hz')
        if not dyn:
            L.append('        []')
        L.append('    static_tf:')
        L.append('      relations:')
        for e in sta:
            L.append(f'        - "{e}"')
        if not sta:
            L.append('        []')
        L.append('    telemetry_edges:   # 보통 tracked_edges 와 동일하게')
        for e in dyn:
            L.append(f'      - "{e}"')
        if not dyn:
            L.append('      []')
        # 표준출력으로만(로그와 분리되도록)
        print('\n' + '\n'.join(L), flush=True)


def main():
    rclpy.init()
    node = Collector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
