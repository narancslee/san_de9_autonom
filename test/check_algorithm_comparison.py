"""Headless ROS comparison on identical single-obstacle and slalom worlds."""
import rclpy

from check_obstacle_demo import check

if __name__ == '__main__':
    rclpy.init()
    try:
        for world, goal in [('single', 2.6), ('slalom', 4.3)]:
            for algorithm in ('contour', 'sector'):
                check(world, goal, algorithm=algorithm,
                      label=f'{world}_{algorithm}')
    finally:
        rclpy.try_shutdown()
