"""
The wrist RealSense D435: a USD camera and its ROS 2 topics, as realsense2_camera has them.

The camera sits in camera_color_optical_frame, the frame the Isaac URDF adds at camera_link,
so it moves with the arm like the real one. Colour and depth come from the same render, so
the depth is aligned to colour, as with align_depth.enable on the real camera.
"""

import omni.graph.core as og
from pxr import Gf
from pxr import Usd
from pxr import UsdGeom
import usdrt.Sdf

GRAPH_PATH = '/World/CameraGraph'
# Only the ratio focal length / aperture sets the field of view; this size per pixel keeps
# both in a realistic millimetre range.
PIXEL_SIZE_MM = 0.003


def find_frame(stage: Usd.Stage, robot_path: str, frame_name: str) -> Usd.Prim:
    """Return the prim of a URDF link under the robot, wherever the importer nested it."""
    for prim in Usd.PrimRange(stage.GetPrimAtPath(robot_path)):
        if prim.GetName() == frame_name:
            return prim
    raise RuntimeError(f'{frame_name} not found under {robot_path}')


def create_camera(stage: Usd.Stage, robot_path: str, config: dict) -> str:
    """Add the camera prim in the optical frame and return its path."""
    frame = find_frame(stage, robot_path, config['frame'])
    camera = UsdGeom.Camera.Define(stage, frame.GetPath().AppendChild('d435_color'))
    # A USD camera looks along -Z with +Y up; the optical frame (REP 103) looks along +Z
    # with +Y down: half a turn about X turns one into the other.
    UsdGeom.XformCommonAPI(camera).SetRotate(Gf.Vec3f(180.0, 0.0, 0.0))
    # Pinhole: fx = focal length * width / horizontal aperture. Square pixels and the
    # principal point in the image centre, as Isaac Sim renders.
    camera.CreateFocalLengthAttr(config['fx'] * PIXEL_SIZE_MM)
    camera.CreateHorizontalApertureAttr(config['width'] * PIXEL_SIZE_MM)
    camera.CreateVerticalApertureAttr(config['height'] * PIXEL_SIZE_MM)
    camera.CreateClippingRangeAttr(Gf.Vec2f(*config['clipping_range']))
    return str(camera.GetPath())


def create_camera_graph(camera_path: str, config: dict) -> None:
    """Render the camera and publish colour, depth and camera_info on every tick."""
    topics = config['topics']
    frame_id = config['frame']
    skip = config['frame_skip']
    keys = og.Controller.Keys
    og.Controller.edit(
        {'graph_path': GRAPH_PATH, 'evaluator_name': 'execution'},
        {
            keys.CREATE_NODES: [
                ('OnPlaybackTick', 'omni.graph.action.OnPlaybackTick'),
                ('RenderProduct', 'isaacsim.core.nodes.IsaacCreateRenderProduct'),
                ('PublishColor', 'isaacsim.ros2.bridge.ROS2CameraHelper'),
                ('PublishDepth', 'isaacsim.ros2.bridge.ROS2CameraHelper'),
                ('PublishInfo', 'isaacsim.ros2.bridge.ROS2CameraInfoHelper'),
            ],
            keys.CONNECT: [
                ('OnPlaybackTick.outputs:tick', 'RenderProduct.inputs:execIn'),
                ('RenderProduct.outputs:execOut', 'PublishColor.inputs:execIn'),
                ('RenderProduct.outputs:execOut', 'PublishDepth.inputs:execIn'),
                ('RenderProduct.outputs:execOut', 'PublishInfo.inputs:execIn'),
                ('RenderProduct.outputs:renderProductPath',
                 'PublishColor.inputs:renderProductPath'),
                ('RenderProduct.outputs:renderProductPath',
                 'PublishDepth.inputs:renderProductPath'),
                ('RenderProduct.outputs:renderProductPath',
                 'PublishInfo.inputs:renderProductPath'),
            ],
            keys.SET_VALUES: [
                ('RenderProduct.inputs:cameraPrim', [usdrt.Sdf.Path(camera_path)]),
                ('RenderProduct.inputs:width', config['width']),
                ('RenderProduct.inputs:height', config['height']),
                ('PublishColor.inputs:type', 'rgb'),
                ('PublishColor.inputs:topicName', topics['color']),
                ('PublishColor.inputs:frameId', frame_id),
                ('PublishColor.inputs:frameSkipCount', skip),
                # 32FC1, metres along the optical axis; nothing in range -> inf.
                ('PublishDepth.inputs:type', 'depth'),
                ('PublishDepth.inputs:topicName', topics['depth']),
                ('PublishDepth.inputs:frameId', frame_id),
                ('PublishDepth.inputs:frameSkipCount', skip),
                ('PublishInfo.inputs:topicName', topics['camera_info']),
                ('PublishInfo.inputs:frameId', frame_id),
                ('PublishInfo.inputs:frameSkipCount', skip),
            ],
        },
    )
