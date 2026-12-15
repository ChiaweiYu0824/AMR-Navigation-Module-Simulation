#!/usr/bin/env python3


import pathlib
import re

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from amr_pkg.navigation.map_reload import register_map_service


def yaml_map(path):
    values = {}
    for raw in pathlib.Path(path).read_text(encoding='utf-8').splitlines():
        line = raw.split('#', 1)[0].strip()
        if ':' not in line:
            continue
        key, value = [part.strip() for part in line.split(':', 1)]
        values[key] = value.strip('"\'')
    origin = [float(v) for v in re.findall(r'[-+]?\d*\.?\d+', values.get('origin', '[0,0,0]'))]
    origin += [0.0] * (3 - len(origin))
    return (pathlib.Path(path).parent / values['image']).resolve(), float(values.get('resolution', 0.05)), origin[:3], int(values.get('negate', 0)), float(values.get('occupied_thresh', 0.65)), float(values.get('free_thresh', 0.25))


def pgm(path):
    raw = pathlib.Path(path).read_bytes()
    pos = 0

    def token():
        nonlocal pos
        while pos < len(raw):
            if raw[pos:pos + 1] == b'#':
                pos = raw.find(b'\n', pos) + 1
                continue
            if chr(raw[pos]).isspace():
                pos += 1
                continue
            break
        start = pos
        while pos < len(raw) and not chr(raw[pos]).isspace():
            pos += 1
        return raw[start:pos].decode('ascii')

    magic, width, height, maxval = token(), int(token()), int(token()), int(token())
    while pos < len(raw) and chr(raw[pos]).isspace():
        pos += 1
    if magic == 'P5':
        pixels = list(raw[pos:pos + width * height])
    elif magic == 'P2':
        pixels = [int(value) for value in re.findall(r'\d+', raw[pos:].decode(errors='ignore'))]
    else:
        raise ValueError(f'unsupported PGM format: {magic}')
    if len(pixels) < width * height:
        raise ValueError('PGM data is truncated')
    return width, height, maxval, pixels[:width * height]


class LiteMapServer(Node):
    def __init__(self):
        super().__init__('map_server')
        self.declare_parameter('map', '')
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher = self.create_publisher(OccupancyGrid, '/lite_map', qos)
        self.reload_map(str(self.get_parameter('map').value))
        register_map_service(self, self.reload_map)
        self.create_timer(1.0, self.publish_map)

    def reload_map(self, path):
        yaml_path = pathlib.Path(path).expanduser().resolve()
        image, resolution, origin, negate, occupied_thresh, free_thresh = yaml_map(yaml_path)
        width, height, maxval, pixels = pgm(image)

        self.message = OccupancyGrid()
        self.message.header.frame_id = 'map'
        self.message.info.resolution = resolution
        self.message.info.width = width
        self.message.info.height = height
        self.message.info.origin.position.x = origin[0]
        self.message.info.origin.position.y = origin[1]
        self.message.info.origin.orientation.w = 1.0
        data = []
        for grid_y in range(height):
            row = height - 1 - grid_y
            for grid_x in range(width):
                value = pixels[row * width + grid_x] / maxval
                occupied = value if negate else 1.0 - value
                if occupied >= occupied_thresh:
                    data.append(100)
                elif occupied <= free_thresh:
                    data.append(0)
                else:
                    data.append(-1)
        self.message.data = data
        self.publish_map()
        self.get_logger().info(f'Lite map: {yaml_path} ({width}x{height}, {resolution:.3f} m/cell)')

    def publish_map(self):
        self.message.header.stamp = self.get_clock().now().to_msg()
        self.publisher.publish(self.message)


def main():
    rclpy.init()
    node = LiteMapServer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
