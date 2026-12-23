"""Show synthetic ground positions and real ROS 2 TrackingNode replies."""
import json
import math
import time
import tkinter as tk

import rclpy
from std_msgs.msg import String


def run(node):
    cmd = node.create_publisher(String, '/demo/command', 10)
    pos = node.create_publisher(String, '/demo/positions', 10)
    replies = []
    node.create_subscription(String, '/demo/offset',
                             lambda msg: replies.append(json.loads(msg.data)), 10)
    root = tk.Tk()
    root.title('JY UAV | ROS 2 tracking')
    canvas = tk.Canvas(root, width=960, height=540, bg='#0b1726', highlightthickness=0)
    canvas.pack()
    white, muted, mint, gold = '#f1f6ff', '#99b2ca', '#4ce0bc', '#ffbf60'

    def label(x, y, value, size=13, color=white):
        canvas.create_text(x, y, anchor='w', text=value, fill=color,
                           font=('DejaVu Sans', size, 'bold'))

    def xy(x, y):
        return 338 + 66*x, 286 - 66*y

    def send(pub, **values):
        pub.publish(String(data=json.dumps(values)))

    start = time.monotonic()
    enabled = resumed = False
    path = []
    received = 0
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.005)
        now = time.monotonic()
        t = now - start
        if not enabled:
            if not (cmd.get_subscription_count() and pos.get_subscription_count()
                    and node.count_publishers('/demo/offset')):
                if t > 12:
                    raise RuntimeError('Start the remapped tracking_node first')
                root.update()
                continue
            send(cmd, enable=True, target_id=1)
            enabled = True
            start = now
            continue
        if t >= 9 and not resumed:
            send(cmd, enable=True, target_id=1)
            resumed = True
        x = -4 + 0.68*t
        y = 1.55*math.sin(0.66*t - 1)
        visible = t < 4 or t >= 8
        if visible:
            send(pos, target_id=1, stamp=node.get_clock().now().nanoseconds*1e-9,
                 offset_x=x, offset_y=y, target_velocity_x=0.68,
                 target_velocity_y=1.023*math.cos(0.66*t - 1))
        if len(replies) > received:
            received = len(replies)
            out = replies[-1]
            print(f'{t:.3f}', json.dumps(out), flush=True)
            if out['enable']:
                path.append((*xy(out['offset_x'], out['offset_y']), visible, resumed))
        canvas.delete('all')
        label(32, 36, 'JY UAV    /    Ground target tracking', 20)
        label(706, 36, f'ROS 2    •    {t:05.2f} s', 16, mint)
        canvas.create_rectangle(28, 80, 646, 489, fill='#102338', outline='#264158')
        for i in range(-4, 5):
            canvas.create_line(*xy(i, -3), *xy(i, 3), fill='#29435b')
            label(xy(i, 0)[0]-7, 469, str(i), 10, muted)
        for i in range(-2, 3):
            canvas.create_line(*xy(-4.5, i), *xy(4.5, i), fill='#29435b')
            label(35, xy(0, i)[1], str(i), 10, muted)
        label(48, 102, 'NORTH  (m)', 10, muted)
        label(548, 443, 'EAST  (m)', 10, muted)
        label(308, 265, 'UAV', 11)
        canvas.create_line(325, 286, 351, 286, fill=white, width=3)
        canvas.create_line(338, 273, 338, 299, fill=white, width=3)
        for a, b in zip(path, path[1:]):
            if a[3] == b[3]:
                canvas.create_line(*a[:2], *b[:2], fill=mint if b[2] else gold, width=4)
        u, v = xy(x, y)
        canvas.create_rectangle(u-8, v-8, u+8, v+8, outline=white, width=2)
        active = replies and out['enable']
        if active:
            u, v = path[-1][:2]
            canvas.create_oval(u-6, v-6, u+6, v+6, fill=mint if visible else gold)
        label(678, 105, 'SYNTHETIC INPUT', 12, muted)
        label(678, 142, 'ID 01   /   ' + ('Visible' if visible else 'Occluded'), 16)
        label(678, 184, 'UAV stationary at (0, 0)', 12, muted)
        label(678, 254, 'ROS 2 OUTPUT', 12, muted)
        state = 'Waiting' if not replies else ('Disabled' if not active else
                                              ('Tracking' if visible else 'Hold / predict'))
        label(678, 295, state, 21, mint if active and visible else gold)
        for i, key in enumerate(('offset_x', 'offset_y')):
            value = f"{out[key]:+5.2f} m" if replies else '...'
            label(678, 350+40*i, f'{key}     {value}', 15)
        label(678, 460, f'{received} messages received', 12, muted)
        label(32, 514, '□   Ground truth', 12)
        label(240, 514, '●   Tracking output', 12, mint)
        label(484, 514, '●   During occlusion', 12, gold)
        label(755, 514, 'Re-enable at 9 s', 11, muted)
        root.update()
        if t >= 12:
            break
        time.sleep(0.046)
    root.destroy()
    stops = [i for i, r in enumerate(replies) if not r['enable']]
    assert len(stops) == 1 and 0 < stops[0] < len(replies)-1
    print('PASS: tracking, timeout stop and reacquisition')


if __name__ == '__main__':
    rclpy.init()
    demo = rclpy.create_node('ground_demo')
    try:
        run(demo)
    finally:
        demo.destroy_node()
        rclpy.shutdown()
