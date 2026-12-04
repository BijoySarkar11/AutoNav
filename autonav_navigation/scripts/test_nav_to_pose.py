#!/usr/bin/env python3
"""
ROS 2 node for sending a robot to different tables based on user input.

This script creates a ROS 2 node that continuously prompts the user to select a table
number (1-5) in the cafe world and publishes the corresponding goal pose for the
robot to navigate to. The script will keep running until the user enters 'q' or presses Ctrl+C.

Publishing Topics:
    /goal_pose/goal (geometry_msgs/PoseStamped): The desired goal pose for the robot

:author: Bijoy Sarkar
:date: December 5, 2024
"""

import math
import subprocess
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from autonav_navigation.posestamped_msg_generator import PoseStampedGenerator


class GoalPublisher(Node):
    """
    ROS 2 node for publishing goal poses to different tables.

    This node allows users to input table numbers and publishes the corresponding
    goal poses for robot navigation.

    Attributes:
        publisher: Publisher object for goal poses
        locations (dict): Dictionary containing x,y coordinates for each table
        pose_generator: Generator for PoseStamped messages
    """

    def __init__(self):
        """
        Initialize the GoalPublisher node.

        Sets up the publisher for goal poses and defines the table locations.
        """
        super().__init__('goal_publisher')

        # Create a publisher that will send goal poses to the robot
        self.publisher = self.create_publisher(PoseStamped, '/goal_pose/goal', 10)
        self.get_logger().info('Goal Publisher node has been initialized')

        # Initialize the PoseStamped message generator
        self.pose_generator = PoseStampedGenerator('pose_generator')

        # Dictionary storing close-approach x,y,yaw coordinates for each room in house.world
        self.locations = {
            '1': {'x': -6.20, 'y': 0.40, 'yaw': 1.57, 'label': 'Bedroom Bedside'},
            '2': {'x': 5.20, 'y': 0.85, 'yaw': 0.00, 'label': 'East Dining Table'},
            '3': {'x': 8.00, 'y': -3.10, 'yaw': 0.00, 'label': 'South-East Kitchen Counter'},
            '4': {'x': -4.50, 'y': -2.20, 'yaw': -1.57, 'label': 'South-West Room'},
            '5': {'x': 1.50, 'y': -0.75, 'yaw': -1.57, 'label': 'Living Room Coffee Table'},
        }

    def publish_goal(self, pos_number):
        """
        Publish a goal pose for the selected position.

        Creates and publishes a PoseStamped message with the coordinates
        corresponding to the selected position number.

        Args:
            pos_number (str): The selected position number ('1' through '5')
        """
        # Get the coordinates for the selected position
        x = self.locations[pos_number]['x']
        y = self.locations[pos_number]['y']
        yaw = self.locations[pos_number]['yaw']

        # Create the PoseStamped message using the generator
        pose_msg = self.pose_generator.create_pose_stamped(
            x=x,
            y=y,
            z=0.0,
            qx=0.0,
            qy=0.0,
            qz=math.sin(yaw / 2.0),
            qw=math.cos(yaw / 2.0),
            frame_id='map'
        )

        # Publish the goal pose
        self.publisher.publish(pose_msg)
        label = self.locations[pos_number]['label']
        self.get_logger().info(f'Goal pose published for Pos {pos_number} ({label})')

    def run_interface(self):
        """
        Run the user interface for position selection.

        Continuously prompts the user to select a position number and publishes
        the corresponding goal pose. Exits when user enters 'q' or Ctrl+C.
        """
        while True:
            # Display available positions
            print("\nAVAILABLE POSITIONS:")
            for pos, info in self.locations.items():
                print(f"Pos {pos} ({info['label']})")

            # Get user input
            user_input = input('\nEnter position number (1-5) or "q" to quit: ').strip()

            # Check if user wants to quit
            if user_input.lower() == 'q':
                break

            # Validate and process user input
            if user_input in self.locations:
                self.publish_goal(user_input)
            else:
                print("Invalid position number! Please enter a number between 1 and 5.")


def main(args=None):
    """
    Main function to initialize and run the ROS 2 node.

    Args:
        args: Command-line arguments (default: None)
    """
    # Initialize ROS 2
    rclpy.init(args=args)

    # Create and run the node
    goal_publisher = GoalPublisher()

    # Open live camera feed window alongside position selection
    cam_proc = subprocess.Popen(
        ['ros2', 'run', 'rqt_image_view', 'rqt_image_view', '/cam_1/color/image_raw'],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )

    try:
        goal_publisher.run_interface()
    except KeyboardInterrupt:
        print("\nShutting down...")
    finally:
        # Clean up
        if cam_proc.poll() is None:
            cam_proc.terminate()
        goal_publisher.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
