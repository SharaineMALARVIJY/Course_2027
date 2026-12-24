#!/usr/bin/env python3
"""Publier l’utilisation CPU de la Pi à partir des compteurs Linux."""

from pathlib import Path
from socket import gethostname

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


def cpu_counters(path=Path('/proc/stat')):
    counters = {}
    for line in path.read_text().splitlines():
        name, *values = line.split()
        if name != 'cpu' and not (name.startswith('cpu') and name[3:].isdigit()):
            continue
        ticks = [int(value) for value in values[:8]]
        # guest et guest_nice sont déjà comptés dans user et nice.
        counters[name] = (sum(ticks), ticks[3] + ticks[4])
    return counters


class CpuMonitor(Node):
    def __init__(self):
        super().__init__('cpu_monitor')
        self.previous = cpu_counters()
        self.publisher = self.create_publisher(DiagnosticArray, '/cpu_usage', 10)
        self.hostname = gethostname()
        self.create_timer(1.0, self.publish_usage)

    def publish_usage(self):
        current = cpu_counters()
        status = DiagnosticStatus(level=DiagnosticStatus.OK, name='CPU',
                                  hardware_id=self.hostname, message='Utilisation en %')
        for name, (total, idle) in current.items():
            if name not in self.previous:
                continue
            old_total, old_idle = self.previous[name]
            elapsed = total - old_total
            busy = elapsed - (idle - old_idle)
            if elapsed > 0 and 0 <= busy <= elapsed:
                status.values.append(KeyValue(key=name, value=f'{100 * busy / elapsed:.1f}'))
        self.previous = current
        message = DiagnosticArray(status=[status])
        message.header.stamp = self.get_clock().now().to_msg()
        self.publisher.publish(message)


def main():
    if not Path('/proc/stat').is_file():
        raise SystemExit('Lancer cpu_monitor sur la Pi : /proc/stat est requis.')
    rclpy.init()
    node = CpuMonitor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
