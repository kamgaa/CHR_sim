"""Show the last eight seconds of actual arm mount deflection in degrees."""

from collections import deque
from math import degrees
import time

import matplotlib.pyplot as plt
import rclpy
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import JointState


def main():
    rclpy.init()
    node = rclpy.create_node('chr_mount_plot')
    samples = deque(maxlen=4000)
    last_received = 0.

    def receive(msg):
        nonlocal last_received
        if list(msg.name) != ['mount_roll', 'mount_pitch'] or len(msg.position) != 2:
            return
        stamp = msg.header.stamp
        t = stamp.sec + 1e-9 * stamp.nanosec
        if samples and t < samples[-1][0]:
            samples.clear()
        if not samples:
            print('Receiving /chr/arm_mount (roll, pitch)', flush=True)
        samples.append((t, degrees(msg.position[0]), degrees(msg.position[1])))
        last_received = time.monotonic()

    node.create_subscription(JointState, '/chr/arm_mount', receive, 250)
    fig, ax = plt.subplots(figsize=(9, 4.4), constrained_layout=True)
    fig.canvas.manager.set_window_title('CHR | Arm mount')
    ax.set(xlabel='Time relative to latest sample (s)', ylabel='Deflection (deg)',
           xlim=(-8, 0), ylim=(-.2, .2))
    ax.grid(alpha=.22)
    ax.axhline(0., color='#64748b', linewidth=.8)
    roll, = ax.plot([], [], color='#00798c', label='Roll', linewidth=1.6)
    pitch, = ax.plot([], [], color='#c65316', label='Pitch', linewidth=1.6)
    ax.legend(loc='upper left', ncol=2)
    title = ax.set_title('Waiting for /chr/arm_mount')
    plt.show(block=False)
    next_frame = 0.
    try:
        while rclpy.ok() and plt.fignum_exists(fig.number):
            rclpy.spin_once(node, timeout_sec=.02)
            now = time.monotonic()
            if now < next_frame:
                continue
            next_frame = now + .06
            if samples:
                end = samples[-1][0]
                while samples[0][0] < end - 8.:
                    samples.popleft()
                ts, x, y = zip(*samples)
                seconds = [t - end for t in ts]
                roll.set_data(seconds, x)
                pitch.set_data(seconds, y)
                span = max(.2, 1.15 * max(map(abs, x + y)))
                ax.set_ylim(-span, span)
                title.set_text(f'Roll  {x[-1]:+.3f}°      Pitch  {y[-1]:+.3f}°'
                               if now - last_received < 1. else 'Paused | No recent data')
                fig.canvas.draw_idle()
            fig.canvas.flush_events()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        plt.close(fig)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
