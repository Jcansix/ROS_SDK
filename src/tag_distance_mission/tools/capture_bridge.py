#!/usr/bin/env python3
"""JSON lines over SSH stdin/stdout; no velocity publisher, no automatic start."""
import json
import queue
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger


def emit(kind, **values):
    print(json.dumps(dict(kind=kind, **values)), flush=True)


def main():
    commands = queue.Queue()
    def reader():
        for line in sys.stdin:
            try:
                commands.put(json.loads(line))
            except ValueError:
                commands.put({'action': 'invalid'})
        commands.put({'action': 'eof'})
    threading.Thread(target=reader, daemon=True).start()
    rclpy.init()
    n = Node('distance_capture_bridge')
    status = [None]
    status_at = [0.]
    def on_status(m):
        status[0] = json.loads(m.data)
        status_at[0] = time.monotonic()
        emit('status', status=status[0])
    subscription = n.create_subscription(String, '/distance/status', on_status, 10)
    heartbeat = n.create_publisher(String, '/distance/capture/heartbeat', 10)
    ack = n.create_publisher(String, '/distance/capture/complete', 10)
    clients = {name: n.create_client(Trigger, '/distance/'+name) for name in ('start', 'stop', 'reset')}
    last_client = -float('inf')
    last_publish = 0.
    active_session = False
    pending = []
    done = False
    def service(name, request_id=None):
        if not clients[name].service_is_ready():
            emit('response', action=name, id=request_id, success=False, message='service unavailable')
            return
        future = clients[name].call_async(Trigger.Request())
        pending.append((name, request_id, future))
    try:
        while rclpy.ok() and not done:
            rclpy.spin_once(n, timeout_sec=.03)
            now = time.monotonic()
            if status[0] and status[0]['state'] == 'DONE':
                active_session = False
            while not commands.empty():
                request = commands.get()
                action = request.get('action')
                s = status[0]
                if action == 'heartbeat':
                    if s and request.get('run_id') == s.get('capture_run_id'):
                        last_client = now
                elif action == 'start':
                    if (not s or not s.get('external_capture') or s['state'] != 'IDLE' or
                            now-status_at[0] > 2 or now-last_client > 2):
                        emit('response', action=action, id=request.get('id'), success=False,
                             message='requires capture mode IDLE and live local heartbeat')
                    else:
                        active_session = True
                        service('start', request.get('id'))
                elif action == 'complete':
                    if (s and now-status_at[0] < 2 and now-last_client < 2 and
                            s['state'] == 'CAPTURE_WAIT' and request.get('token') == s.get('capture_token')):
                        payload = json.dumps({'token': request['token'], 'final': bool(request.get('final', False))})
                        ack.publish(String(data=payload))
                    else:
                        emit('response', action=action, success=False, message='stale or wrong capture token')
                elif action in ('stop', 'reset'):
                    service(action, request.get('id'))
                elif action in ('eof', 'invalid'):
                    if active_session:
                        service('stop')
                    done = True
            if now-last_client <= 2 and now-last_publish >= .4 and status[0]:
                heartbeat.publish(String(data=status[0].get('capture_run_id', '')))
                last_publish = now
            elif active_session and now-last_client > 2:
                service('stop')
                emit('error', message='local coordinator heartbeat lost')
                done = True
            for item in pending[:]:
                name, request_id, future = item
                if future.done():
                    response = future.result()
                    emit('response', action=name, id=request_id, success=response.success, message=response.message)
                    pending.remove(item)
        # Let an explicit stop request complete before tearing down SSH bridge.
        end = time.monotonic()+1
        while pending and time.monotonic() < end:
            rclpy.spin_once(n, timeout_sec=.05)
            pending[:] = [item for item in pending if not item[2].done()]
    finally:
        n.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
