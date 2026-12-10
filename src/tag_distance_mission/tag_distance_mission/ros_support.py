"""Timestamp and pose conversion shared by ROS adapters."""
from tag_distance_mission.geometry import pose_matrix


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def matrix_from_message(message):
    p, q = message.pose.position, message.pose.orientation
    return pose_matrix([p.x, p.y, p.z], [q.x, q.y, q.z, q.w])


def run_node(factory, args=None, finished=None):
    import signal
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.signals import SignalHandlerOptions

    def interrupt(signum, frame):
        raise KeyboardInterrupt

    # Keep the context alive long enough to publish the final stop. Humble's
    # default handlers shut it down before Node.destroy_node can publish.
    previous = {sig: signal.getsignal(sig) for sig in (signal.SIGINT, signal.SIGTERM)}
    node = None
    try:
        rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
        for sig in previous:
            signal.signal(sig, interrupt)
        node = factory()
        if finished is None:
            rclpy.spin(node)
        else:
            while rclpy.ok() and not finished(node):
                rclpy.spin_once(node, timeout_sec=.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            if node is not None:
                node.destroy_node()
        finally:
            if rclpy.ok():
                rclpy.shutdown()
            for sig, handler in previous.items():
                signal.signal(sig, handler)
