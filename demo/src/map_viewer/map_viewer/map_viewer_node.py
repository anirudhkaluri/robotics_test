"""Map viewer node: top-down PNG of the world with LLM-based robot marking."""

import base64
import io
import json
import math
import os
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any
from urllib import error, request

from nav_msgs.msg import Odometry
from PIL import Image, ImageDraw, ImageFont
import rclpy
from rclpy.node import Node
from std_msgs.msg import String


def _quaternion_to_yaw(q) -> float:
    """Extract yaw from a quaternion."""
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class MapViewerNode(Node):
    """Generates a top-down 2D PNG of the Gazebo world and marks robot position."""

    def __init__(self) -> None:
        super().__init__('map_viewer_node')

        self.declare_parameter('world_file_path', '')
        self.declare_parameter('output_dir', '/workspace/output')
        self.declare_parameter('image_width', 800)
        self.declare_parameter('image_height', 600)
        self.declare_parameter('padding', 50)
        self.declare_parameter('groq_api_key', '')
        self.declare_parameter('groq_model', 'llama-3.2-11b-vision-preview')
        self.declare_parameter('status_topic', '/map_viewer_status')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('capture_delay_sec', 10.0)

        status_topic = self._str_param('status_topic')
        odom_topic = self._str_param('odom_topic')

        self._status_pub = self.create_publisher(String, status_topic, 10)

        # Parse the world file for wall geometry
        world_path = self._str_param('world_file_path')
        if not world_path:
            raise RuntimeError('world_file_path parameter is required')
        self._walls = self._parse_world_file(world_path)
        self.get_logger().info(
            f'Parsed {len(self._walls)} static models from {world_path}'
        )

        # Robot state from odometry
        self._robot_x = 0.0
        self._robot_y = 0.0
        self._robot_yaw = 0.0
        self._odom_received = False
        self._capture_done = False

        self._odom_sub = self.create_subscription(
            Odometry, odom_topic, self._odom_callback, 10
        )

        delay = self._float_param('capture_delay_sec')
        self._capture_timer = self.create_timer(delay, self._capture_callback)

        self._publish_status('Map viewer ready. Waiting for odometry...')

    # ------------------------------------------------------------------ odom
    def _odom_callback(self, msg: Odometry) -> None:
        self._robot_x = msg.pose.pose.position.x
        self._robot_y = msg.pose.pose.position.y
        self._robot_yaw = _quaternion_to_yaw(msg.pose.pose.orientation)
        if not self._odom_received:
            self._odom_received = True
            self._publish_status(
                f'Odom received: x={self._robot_x:.2f}, '
                f'y={self._robot_y:.2f}, yaw={self._robot_yaw:.2f}'
            )

    # -------------------------------------------------------------- capture
    def _capture_callback(self) -> None:
        if self._capture_done:
            return
        if not self._odom_received:
            self._publish_status('Still waiting for odometry...')
            return

        self._capture_done = True
        self._capture_timer.cancel()

        try:
            self._publish_status('Generating top-down map image...')
            img_w = self._int_param('image_width')
            img_h = self._int_param('image_height')
            padding = self._int_param('padding')

            # 1 -- render clean map
            base_img, bounds = self._render_map(img_w, img_h, padding)
            output_dir = Path(self._str_param('output_dir'))
            output_dir.mkdir(parents=True, exist_ok=True)
            base_path = output_dir / 'map_base.png'
            base_img.save(str(base_path))
            self._publish_status(f'Base map saved: {base_path}')

            # 2 -- robot pixel position
            robot_px, robot_py = self._world_to_pixel(
                self._robot_x, self._robot_y, bounds, img_w, img_h, padding
            )

            # 3 -- encode for LLM
            buf = io.BytesIO()
            base_img.save(buf, format='PNG')
            img_b64 = base64.b64encode(buf.getvalue()).decode('utf-8')

            # 4 -- call LLM
            self._publish_status('Sending map to LLM for position analysis...')
            llm_response = self._call_llm(img_b64, bounds)
            self._publish_status(f'LLM: {llm_response}')

            # 5 -- draw robot marker
            annotated = base_img.copy()
            self._draw_robot_marker(annotated, robot_px, robot_py, self._robot_yaw)

            # 6 -- overlay LLM text
            self._draw_text_overlay(annotated, llm_response)

            # 7 -- save
            out_path = output_dir / 'map_annotated.png'
            annotated.save(str(out_path))
            self._publish_status(f'Annotated map saved: {out_path}')

        except Exception as exc:
            self._publish_status(f'Capture error: {exc}')
            self.get_logger().error(f'Capture failed: {exc}')

    # --------------------------------------------------------- world parsing
    def _parse_world_file(self, path: str) -> list[dict[str, Any]]:
        """Extract static box geometries from an SDF world file."""
        tree = ET.parse(path)
        root = tree.getroot()
        walls: list[dict[str, Any]] = []

        for model in root.iter('model'):
            static_el = model.find('static')
            if static_el is None or static_el.text.strip().lower() != 'true':
                continue

            name = model.get('name', 'unknown')
            pose_el = model.find('pose')
            if pose_el is None:
                continue
            pose_vals = [float(v) for v in pose_el.text.strip().split()]
            if len(pose_vals) < 6:
                continue
            mx, my, _mz, _mr, _mp, myaw = pose_vals

            for link in model.iter('link'):
                link_pose = [0.0] * 6
                lp_el = link.find('pose')
                if lp_el is not None:
                    lp = [float(v) for v in lp_el.text.strip().split()]
                    if len(lp) >= 6:
                        link_pose = lp

                for geom in link.iter('geometry'):
                    box = geom.find('box')
                    if box is None:
                        continue
                    size_el = box.find('size')
                    if size_el is None:
                        continue
                    sv = [float(v) for v in size_el.text.strip().split()]
                    if len(sv) < 3:
                        continue

                    walls.append({
                        'name': name,
                        'x': mx + link_pose[0],
                        'y': my + link_pose[1],
                        'yaw': myaw + link_pose[5],
                        'sx': sv[0], 'sy': sv[1],
                    })
                    break
        return walls

    # ------------------------------------------------------------ rendering
    def _wall_corners(self, w: dict) -> list[tuple[float, float]]:
        """Compute the four 2D corners of a wall box in world coords."""
        hx, hy = w['sx'] / 2, w['sy'] / 2
        local = [(-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy)]
        c, s = math.cos(w['yaw']), math.sin(w['yaw'])
        return [
            (w['x'] + dx * c - dy * s, w['y'] + dx * s + dy * c)
            for dx, dy in local
        ]

    def _compute_bounds(self) -> tuple[float, float, float, float]:
        """Get the world-coordinate bounding box of all walls."""
        xs, ys = [], []
        for w in self._walls:
            for wx, wy in self._wall_corners(w):
                xs.append(wx)
                ys.append(wy)
        if not xs:
            return -6.0, 6.0, -3.0, 3.0
        margin = 1.5
        return min(xs) - margin, max(xs) + margin, min(ys) - margin, max(ys) + margin

    def _world_to_pixel(self, wx, wy, bounds, img_w, img_h, padding):
        """Convert world X,Y to image pixel X,Y."""
        x_min, x_max, y_min, y_max = bounds
        sx = (img_w - 2 * padding) / (x_max - x_min)
        sy = (img_h - 2 * padding) / (y_max - y_min)
        scale = min(sx, sy)
        map_w = (x_max - x_min) * scale
        map_h = (y_max - y_min) * scale
        ox = (img_w - map_w) / 2
        oy = (img_h - map_h) / 2
        # Y is flipped: world +Y is up, image +Y is down
        return int(ox + (wx - x_min) * scale), int(oy + (y_max - wy) * scale)

    def _render_map(self, img_w, img_h, padding):
        """Render all walls onto a white PIL image and return it with bounds."""
        bounds = self._compute_bounds()
        img = Image.new('RGB', (img_w, img_h), (255, 255, 255))
        draw = ImageDraw.Draw(img)
        for w in self._walls:
            corners = self._wall_corners(w)
            px = [self._world_to_pixel(cx, cy, bounds, img_w, img_h, padding)
                  for cx, cy in corners]
            draw.polygon(px, fill=(128, 128, 128), outline=(64, 64, 64))
        return img, bounds

    def _draw_robot_marker(self, img, px, py, yaw):
        """Draw a red circle + heading arrow at the robot's pixel position."""
        draw = ImageDraw.Draw(img)
        r = 10
        draw.ellipse([px - r, py - r, px + r, py + r],
                      fill=(255, 0, 0), outline=(160, 0, 0), width=2)
        arrow = 22
        ax = px + int(arrow * math.cos(yaw))
        # negative because image Y is flipped vs world Y
        ay = py - int(arrow * math.sin(yaw))
        draw.line([(px, py), (ax, ay)], fill=(255, 0, 0), width=3)

    def _draw_text_overlay(self, img, text):
        """Draw the LLM response as a text bar at the bottom of the image."""
        draw = ImageDraw.Draw(img)
        if len(text) > 200:
            text = text[:197] + '...'
        try:
            font = ImageFont.truetype(
                '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf', 13)
        except (IOError, OSError):
            font = ImageFont.load_default()
        y = img.height - 45
        draw.rectangle([0, y - 5, img.width, img.height], fill=(0, 0, 0))
        draw.text((10, y), f'LLM: {text}', fill=(255, 255, 255), font=font)

    # ----------------------------------------------------------------- LLM
    def _call_llm(self, img_b64: str, bounds: tuple) -> str:
        """Send the map image + robot coords to Groq vision model."""
        api_key = self._str_param('groq_api_key') or os.environ.get(
            'GROQ_API_KEY', '')
        if not api_key:
            return 'No API key — skipping LLM analysis'

        x_min, x_max, y_min, y_max = bounds
        payload = {
            'model': self._str_param('groq_model'),
            'temperature': 0.3,
            'max_tokens': 300,
            'messages': [{
                'role': 'user',
                'content': [
                    {
                        'type': 'text',
                        'text': (
                            'This is a top-down 2D map of a Gazebo simulation. '
                            'Gray rectangles are walls forming a straight lane. '
                            f'World X range: [{x_min:.1f}, {x_max:.1f}], '
                            f'Y range: [{y_min:.1f}, {y_max:.1f}]. '
                            f'The TurtleBot3 Burger robot is at '
                            f'x={self._robot_x:.2f}, y={self._robot_y:.2f}, '
                            f'heading={math.degrees(self._robot_yaw):.1f} deg. '
                            'Describe the robot position relative to the lane '
                            'walls: is it centred, closer to the left wall, or '
                            'the right wall? Which direction along the lane is '
                            'it facing? Keep the answer to two sentences.'
                        ),
                    },
                    {
                        'type': 'image_url',
                        'image_url': {
                            'url': f'data:image/png;base64,{img_b64}',
                        },
                    },
                ],
            }],
        }

        body = json.dumps(payload).encode('utf-8')
        http_req = request.Request(
            'https://api.groq.com/openai/v1/chat/completions',
            data=body,
            headers={
                'Authorization': f'Bearer {api_key}',
                'Content-Type': 'application/json',
            },
            method='POST',
        )

        try:
            with request.urlopen(http_req, timeout=30) as resp:
                resp_body = resp.read().decode('utf-8')
        except error.HTTPError as exc:
            detail = exc.read().decode('utf-8', errors='replace')
            return f'LLM API error (HTTP {exc.code}): {detail}'
        except error.URLError as exc:
            return f'Cannot reach LLM API: {exc.reason}'

        data = json.loads(resp_body)
        return data['choices'][0]['message']['content']

    # ------------------------------------------------------------ helpers
    def _publish_status(self, message: str) -> None:
        msg = String()
        msg.data = message
        self._status_pub.publish(msg)
        self.get_logger().info(message)

    def _str_param(self, name: str) -> str:
        return self.get_parameter(name).get_parameter_value().string_value

    def _float_param(self, name: str) -> float:
        return self.get_parameter(name).get_parameter_value().double_value

    def _int_param(self, name: str) -> int:
        return self.get_parameter(name).get_parameter_value().integer_value


def main(args=None):
    rclpy.init(args=args)
    node = MapViewerNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
