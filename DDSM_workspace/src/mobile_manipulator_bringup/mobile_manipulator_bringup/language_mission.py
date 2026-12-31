"""Turn a text command and current camera frame into a safe mission request.

The vision-language model chooses only whether to start the configured cube
transfer, describe the current view, or reject the request. ROS planners and
controllers remain responsible for all navigation and arm motion.
"""
import base64
from concurrent.futures import ThreadPoolExecutor
import json
import time
from urllib.error import HTTPError, URLError
from urllib.request import Request, urlopen

import cv2
import numpy as np
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String
from std_srvs.srv import Trigger


SCHEMA = {
    'type': 'object',
    'properties': {
        'action': {'type': 'string', 'enum': ['start_pick_place', 'inspect', 'unsupported']},
        'reply': {'type': 'string'},
    },
    'required': ['action', 'reply'],
    'additionalProperties': False,
}

INSTRUCTIONS = """You interpret an operator command for a simulated mobile manipulator.
The only supported movement is the already configured mission: pick up the red
cube from the pickup counter and carry it to the green marker on the drop-off
counter. Commands with flexible wording that clearly request this exact task
map to start_pick_place. Do not infer different objects, locations, or motions.
Use inspect for questions about the supplied camera image and answer only from
visible evidence. Use unsupported for other actions, ambiguity, or missing
details. Never return coordinates, joint values, velocities, or other controls.
Return exactly the requested JSON object."""


def encode_jpeg(message):
    channels = {'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4}.get(message.encoding)
    if channels is None:
        raise ValueError(f'unsupported camera encoding: {message.encoding}')
    rows = np.frombuffer(message.data, dtype=np.uint8).reshape(message.height, message.step)
    pixels = rows[:, :message.width * channels].reshape(message.height, message.width, channels)
    if message.encoding == 'rgb8':
        pixels = cv2.cvtColor(pixels, cv2.COLOR_RGB2BGR)
    elif message.encoding == 'rgba8':
        pixels = cv2.cvtColor(pixels, cv2.COLOR_RGBA2BGR)
    elif message.encoding == 'bgra8':
        pixels = cv2.cvtColor(pixels, cv2.COLOR_BGRA2BGR)
    if pixels.shape[1] > 640:
        height = max(1, round(pixels.shape[0] * 640 / pixels.shape[1]))
        pixels = cv2.resize(pixels, (640, height), interpolation=cv2.INTER_AREA)
    ok, encoded = cv2.imencode('.jpg', pixels, [cv2.IMWRITE_JPEG_QUALITY, 80])
    if not ok:
        raise ValueError('could not encode camera frame')
    return 'data:image/jpeg;base64,' + base64.b64encode(encoded).decode('ascii')


def ask_model(model, endpoint, command, image_url, timeout):
    payload = {
        'model': model,
        'messages': [
            {'role': 'system', 'content': INSTRUCTIONS},
            {'role': 'user', 'content': [
                {'type': 'text', 'text': command},
                {'type': 'image_url', 'image_url': {'url': image_url, 'detail': 'low'}},
            ]},
        ],
        'max_tokens': 200,
        'temperature': 0,
        'response_format': {'type': 'json_schema', 'json_schema': {
            'name': 'mission_intent', 'strict': True, 'schema': SCHEMA,
        }},
    }
    request = Request(
        endpoint,
        data=json.dumps(payload).encode('utf-8'),
        headers={'Content-Type': 'application/json'},
    )
    try:
        with urlopen(request, timeout=timeout) as response:
            body = json.load(response)
    except HTTPError as error:
        with error:
            detail = error.read(1024).decode(errors='replace')
        raise RuntimeError(f'local model server returned HTTP {error.code}: {detail}') from error
    except URLError as error:
        raise RuntimeError(f'could not reach the local model server: {error.reason}') from error

    text = body['choices'][0]['message']['content']
    result = json.loads(text)
    if (not isinstance(result, dict) or set(result) != {'action', 'reply'}
            or result['action'] not in ('start_pick_place', 'inspect', 'unsupported')
            or not isinstance(result['reply'], str)):
        raise ValueError('vision model returned an invalid mission decision')
    return result['action'], result['reply'][:400]


class LanguageMission(Node):
    def __init__(self):
        super().__init__('language_mission')
        self.model = self.declare_parameter('model', 'qwen3-vl').value
        self.endpoint = self.declare_parameter(
            'endpoint', 'http://127.0.0.1:8080/v1/chat/completions').value
        self.timeout = float(self.declare_parameter('request_timeout', 180.0).value)
        self.frame_max_age = float(self.declare_parameter('frame_max_age', 5.0).value)
        self.image = None
        self.inference = None
        self.start_request = None
        self.worker = ThreadPoolExecutor(max_workers=1)
        self.cb = ReentrantCallbackGroup()
        self.start_client = self.create_client(Trigger, '/mission/start', callback_group=self.cb)
        status_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status = self.create_publisher(String, '/mission/language_status', status_qos)
        self.create_subscription(String, '/mission/language_command', self.on_command, 10,
                                 callback_group=self.cb)
        self.create_subscription(Image, '/camera/image', self.on_image, qos_profile_sensor_data,
                                 callback_group=self.cb)
        self.create_timer(0.2, self.poll, callback_group=self.cb)
        self.get_logger().info(
            f'Listening for commands using local vision model {self.model} at {self.endpoint}')

    def say(self, message):
        self.status.publish(String(data=message))
        self.get_logger().info(message)

    def on_image(self, message):
        self.image = (time.monotonic(), message)

    def on_command(self, message):
        command = message.data.strip()
        if not command or len(command) > 1000:
            self.say('Enter a command between 1 and 1000 characters.')
            return
        if self.inference is not None or self.start_request is not None:
            self.say('A command is already being processed.')
            return
        if self.image is None or time.monotonic() - self.image[0] > self.frame_max_age:
            self.say('No fresh chassis camera frame is available yet.')
            return
        try:
            image_url = encode_jpeg(self.image[1])
        except (ValueError, cv2.error) as error:
            self.say(f'Could not prepare the camera frame: {error}')
            return
        self.inference = self.worker.submit(
            ask_model, self.model, self.endpoint, command, image_url, self.timeout)
        self.say('Checking the command against the configured task.')

    def poll(self):
        if self.start_request is not None:
            if not self.start_request.done():
                return
            request, self.start_request = self.start_request, None
            try:
                result = request.result()
                self.say(f'Mission {"started" if result.success else "rejected"}: {result.message}')
            except Exception as error:  # service shutdown or transport error
                self.say(f'Mission start request failed: {error}')

        if self.inference is None or not self.inference.done():
            return
        inference, self.inference = self.inference, None
        try:
            action, reply = inference.result()
        except Exception as error:  # API, timeout, or response parsing error
            self.say(f'Could not interpret command: {error}')
            return
        self.say(reply)
        if action != 'start_pick_place':
            return
        if not self.start_client.service_is_ready():
            self.say('Mission coordinator is unavailable; launch with mission:=true.')
            return
        self.start_request = self.start_client.call_async(Trigger.Request())


def main(args=None):
    rclpy.init(args=args)
    node = LanguageMission()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.worker.shutdown(wait=False, cancel_futures=True)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
