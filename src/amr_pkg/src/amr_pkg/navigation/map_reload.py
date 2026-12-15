from pathlib import Path

from nav_msgs.srv import LoadMap
from rclpy.parameter import Parameter


def register_map_service(node, loader):
    def callback(request, response):
        try:
            path = str(Path(request.map_url).expanduser().resolve(strict=True))
            loader(path)
            node.set_parameters([Parameter('map', value=path)])
            response.result = LoadMap.Response.RESULT_SUCCESS
        except Exception as error:
            node.get_logger().error(str(error))
            response.result = LoadMap.Response.RESULT_INVALID_MAP_DATA
        return response
    node.create_service(LoadMap, node.get_name() + '/load_map', callback)
