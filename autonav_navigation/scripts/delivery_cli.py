#!/usr/bin/env python3
"""
Interactive Autonomous Delivery Console for the AutoNav rover.

Supports purely autonomous LiDAR-based navigation to any (x, y) coordinates or
room preset, controlling the cargo chamber lid sequence (open -> wait -> close ->
navigate -> open -> wait -> close).

:author: Bijoy Sarkar
"""

import math
import subprocess
import sys

from autonav_msgs.action import DeliverItem
from autonav_msgs.srv import SetChamberLid
from autonav_navigation.posestamped_msg_generator import PoseStampedGenerator
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node


ROOM_PRESETS = {
    '1': {'x': -6.20, 'y': 0.40, 'yaw': 1.57, 'label': 'Bedroom Bedside'},
    '2': {'x': 5.20, 'y': 0.85, 'yaw': 0.00, 'label': 'East Dining Table'},
    '3': {'x': 8.00, 'y': -3.10, 'yaw': 0.00, 'label': 'South-East Kitchen Counter'},
    '4': {'x': -4.50, 'y': -2.20, 'yaw': -1.57, 'label': 'South-West Room'},
    '5': {'x': 1.50, 'y': -0.75, 'yaw': -1.57, 'label': 'Living Room Coffee Table'},
    '6': {'x': 0.00, 'y': 0.00, 'yaw': 0.00, 'label': 'Living Room Center (Home)'},
}


class DeliveryCLI(Node):
    """Interactive terminal client for the AutoNav delivery system."""

    def __init__(self):
        super().__init__('delivery_cli')
        self.pose_gen = PoseStampedGenerator('delivery_pose_generator')
        self.deliver_client = ActionClient(self, DeliverItem, '/deliver_item')
        self.lid_client = self.create_client(SetChamberLid, '/chamber/set_lid')
        self.cam_proc = None

    def _make_pose(self, x: float, y: float, yaw: float = 0.0):
        return self.pose_gen.create_pose_stamped(
            x=x,
            y=y,
            z=0.0,
            qx=0.0,
            qy=0.0,
            qz=math.sin(yaw / 2.0),
            qw=math.cos(yaw / 2.0),
            frame_id='map',
        )

    def _prompt_destination(self, prompt_label: str):
        """Let the user choose a room preset (1-6) or enter arbitrary (x, y) coordinates."""
        print(f'\n{prompt_label}:')
        print('  Enter a preset (1-6) OR custom coordinates as "x,y" (e.g. "8.2, -3.1"):')
        for k, info in ROOM_PRESETS.items():
            print(f"    [{k}] {info['label']} ({info['x']:.2f}, {info['y']:.2f})")

        raw = input('> ').strip()
        if raw in ROOM_PRESETS:
            info = ROOM_PRESETS[raw]
            return info['label'], self._make_pose(info['x'], info['y'], info['yaw'])

        if ',' in raw or ' ' in raw:
            parts = raw.replace(',', ' ').split()
            if len(parts) == 2:
                try:
                    x, y = float(parts[0]), float(parts[1])
                    return f'({x:.2f}, {y:.2f})', self._make_pose(x, y)
                except ValueError:
                    pass

        print('Invalid input.')
        return None, None

    def set_lid(self, open_lid: bool):
        """Call /chamber/set_lid service."""
        if not self.lid_client.wait_for_service(timeout_sec=3.0):
            print('Error: /chamber/set_lid service is not available. Is navigation running?')
            return
        req = SetChamberLid.Request()
        req.open = open_lid
        future = self.lid_client.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        res = future.result()
        if res is not None:
            print(f'-> {res.message}')
        else:
            print('-> Failed to call /chamber/set_lid')

    def send_delivery(self, skip_pickup_nav: bool):
        """Dispatch an autonomous delivery mission."""
        if not self.deliver_client.wait_for_server(timeout_sec=3.0):
            print('Error: /deliver_item action server is not available. Is navigation running?')
            return

        goal = DeliverItem.Goal()
        goal.skip_pickup_nav = skip_pickup_nav

        if skip_pickup_nav:
            goal.pickup_room = 'Current Location'
            goal.pickup_pose = self._make_pose(0.0, 0.0)
        else:
            pickup_label, pickup_pose = self._prompt_destination('SELECT PICKUP LOCATION')
            if pickup_pose is None:
                return
            goal.pickup_room = pickup_label
            goal.pickup_pose = pickup_pose

        dropoff_label, dropoff_pose = self._prompt_destination('SELECT DESTINATION LOCATION')
        if dropoff_pose is None:
            return
        goal.dropoff_room = dropoff_label
        goal.dropoff_pose = dropoff_pose

        goal.item_name = input('\nItem description [Package]: ').strip() or 'Package'

        if skip_pickup_nav:
            print(
                f'\nStarting delivery of "{goal.item_name}" to {goal.dropoff_room} '
                '(opening cargo -> waiting -> closing -> autonomous LiDAR nav -> opening -> closing)...'
            )
        else:
            print(
                f'\nDispatching pickup "{goal.item_name}" at {goal.pickup_room} '
                f'-> deliver to {goal.dropoff_room}...'
            )

        last_state = {'val': None}

        def feedback_cb(fb_msg):
            fb = fb_msg.feedback
            if fb.state != last_state['val'] or fb.distance_remaining > 0.0:
                last_state['val'] = fb.state
                if fb.distance_remaining > 0.0:
                    print(
                        f'  [STATUS] {fb.state} | remaining: {fb.distance_remaining:.2f} m',
                        flush=True,
                    )
                else:
                    print(f'  [STATUS] {fb.state}', flush=True)

        send_future = self.deliver_client.send_goal_async(goal, feedback_callback=feedback_cb)
        rclpy.spin_until_future_complete(self, send_future)
        goal_handle = send_future.result()

        if not goal_handle or not goal_handle.accepted:
            print('Delivery goal was rejected (Nav2 may still be starting up or busy).')
            return

        result_future = goal_handle.get_result_async()
        try:
            rclpy.spin_until_future_complete(self, result_future)
            res = result_future.result().result
            print(f'\n[RESULT] {res.message}')
        except KeyboardInterrupt:
            print('\nCanceling delivery mission...')
            cancel_future = goal_handle.cancel_goal_async()
            rclpy.spin_until_future_complete(self, cancel_future, timeout_sec=3.0)

    def open_camera_view(self):
        """Open rqt_image_view on /cam_1/color/image_raw."""
        if self.cam_proc is None or self.cam_proc.poll() is not None:
            self.cam_proc = subprocess.Popen(
                ['ros2', 'run', 'rqt_image_view', 'rqt_image_view', '/cam_1/color/image_raw'],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
            print('Launched rqt_image_view for /cam_1/color/image_raw.')
        else:
            print('Camera view is already open.')

    def run(self):
        """Run main interactive menu."""
        while rclpy.ok():
            print('\n=== AutoNav Autonomous Delivery Console ===')
            print('  [1] Load here & deliver to destination (open -> wait -> close -> navigate -> open -> close)')
            print('  [2] Pickup at location & deliver to destination')
            print('  [3] Open cargo chamber lid')
            print('  [4] Close cargo chamber lid')
            print('  [5] Open live rover camera feed')
            print('  [q] Quit')
            choice = input('Choose an option: ').strip().lower()

            if choice == '1':
                self.send_delivery(skip_pickup_nav=True)
            elif choice == '2':
                self.send_delivery(skip_pickup_nav=False)
            elif choice == '3':
                self.set_lid(True)
            elif choice == '4':
                self.set_lid(False)
            elif choice == '5':
                self.open_camera_view()
            elif choice == 'q':
                break
            else:
                print('Invalid choice.')

    def cleanup(self):
        if self.cam_proc is not None and self.cam_proc.poll() is None:
            self.cam_proc.terminate()


def main(args=None):
    rclpy.init(args=args)
    cli = DeliveryCLI()
    try:
        cli.run()
    except KeyboardInterrupt:
        print('\nShutting down Delivery CLI...')
    finally:
        cli.cleanup()
        cli.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
