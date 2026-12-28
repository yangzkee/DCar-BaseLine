"""Lightweight ROS adapter. Run this OR the full ROS 2 bridge on a port."""
import json
import os
import threading
import time

from .protocol import quaternion
from .tasks import Tasks


def main():
    import rclpy
    rclpy.init()
    node = rclpy.create_node('dcar_tasks')
    try:
        run(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main_ros1():
    import rospy
    rospy.init_node('dcar_tasks')
    run(None)


def run(node):
    import serial
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String

    if node is None:
        import rospy
        param = lambda key, value: rospy.get_param('~'+key, value)
        publisher = lambda name, cls: rospy.Publisher(name, cls, queue_size=10)
        listen = lambda name, cls, cb: rospy.Subscriber(name, cls, cb, queue_size=1)
        stamp = rospy.Time.now
        running = lambda: not rospy.is_shutdown()
        spin = lambda: time.sleep(.005)
    else:
        import rclpy
        param = lambda key, value: node.declare_parameter(key, value).value
        publisher = lambda name, cls: node.create_publisher(cls, name, 10)
        listen = lambda name, cls, cb: node.create_subscription(cls, name, cb, 1)
        stamp = lambda: node.get_clock().now().to_msg()
        running = rclpy.ok
        spin = lambda: rclpy.spin_once(node, timeout_sec=.005)

    status = publisher('task_status', String)
    outputs = {'odom': publisher('odom', Odometry), 'map': publisher('map_odom', Odometry)}

    def publish(name, sample):
        msg = Odometry()
        msg.header.stamp, msg.header.frame_id, msg.child_frame_id = stamp(), name, 'base_link'
        pos, rot = msg.pose.pose.position, msg.pose.pose.orientation
        pos.x, pos.y, pos.z = sample.position
        rot.x, rot.y, rot.z, rot.w = quaternion(sample.rpy)
        v = msg.twist.twist.linear
        v.x, v.y, v.z = sample.body_velocity
        # MapOdom has no angular rate. Plain chassis gyro fields can be placeholders.
        if sample.gyro is not None:
            msg.twist.twist.angular.z = sample.gyro[2]
        outputs[name].publish(msg)

    def report(event):
        status.publish(String(data=json.dumps(event)))

    lock = threading.Lock()
    with serial.Serial(param('port', '/dev/ttyUSB0'), param('baud', 460800),
                       timeout=0, write_timeout=.2, exclusive=True if os.name == "posix" else None) as port:
        def send(data):
            if port.write(data) != len(data):
                raise IOError('Short DFLink write')

        tasks = Tasks(send, report, publish, param('enable_motion', False))
        tasks.subscribe()
        closed = False

        def callback(msg):
            nonlocal closed
            with lock:
                if closed:
                    return
                try:
                    if isinstance(msg, String):
                        tasks.command(msg.data, time.monotonic())
                    elif msg.linear.z or msg.angular.x or msg.angular.y:
                        tasks.drive(0., 0., 0., time.monotonic())
                        raise ValueError('Only vx, vy and wz are supported')
                    else:
                        tasks.drive(msg.linear.x, msg.linear.y, msg.angular.z, time.monotonic())
                except (ValueError, TypeError, OverflowError, RecursionError) as exc:
                    report(dict(event='rejected', reason=str(exc)))
                except OSError:
                    closed = True
                    raise

        subscriptions = [listen('task', String, callback), listen('cmd_vel', Twist, callback)]
        try:
            while running() and not closed:
                spin()
                with lock:
                    tasks.service(port.read(4096), time.monotonic())
        finally:
            with lock:
                closed = True
                tasks.cancel()
            del subscriptions
