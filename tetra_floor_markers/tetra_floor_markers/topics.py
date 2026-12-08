"""토픽 이름 계산 (ROS 없이 테스트한다)."""


def camera_info_topic_for(image_topic: str) -> str:
    """영상 토픽과 같은 이름공간의 camera_info. '/camera/image_raw' → '/camera/camera_info'.

    image_transport 관례대로 마지막 이름만 camera_info 로 바꾼다.
    """
    namespace, separator, _ = image_topic.rstrip('/').rpartition('/')
    if not separator:
        return 'camera_info'
    return f'{namespace}/camera_info'
