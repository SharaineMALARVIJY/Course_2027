"""Vérifier la correspondance entre les repères optique et mécanique."""

from geometry_msgs.msg import Quaternion, TransformStamped
import numpy as np
import pytest
from rgbd_perception.test_pointcloud import camera_points
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformException


def test_optical_cloud_matches_webots():
    """Un même point doit donner les mêmes coordonnées avec les deux pilotes."""
    tf_buffer = Buffer()
    tf = TransformStamped()
    tf.header.frame_id = 'camera_link'
    tf.child_frame_id = 'camera_color_optical_frame'
    tf.transform.rotation = Quaternion(x=-0.5, y=0.5, z=-0.5, w=0.5)
    tf.transform.translation.x = 0.02
    tf_buffer.set_transform_static(tf, 'test')

    optical = create_cloud_xyz32(Header(frame_id=tf.child_frame_id), [[0.10, -0.05, 1.0]])
    webots = create_cloud_xyz32(Header(frame_id='camera_link'), [[1.02, -0.10, 0.05]])
    np.testing.assert_allclose(camera_points(optical, tf_buffer), camera_points(webots, tf_buffer))


def test_missing_transform():
    """Écarter un nuage dont le repère est inconnu."""
    cloud = create_cloud_xyz32(Header(frame_id='unknown'), [[0.0, 0.0, 1.0]])
    with pytest.raises(TransformException):
        camera_points(cloud, Buffer())
