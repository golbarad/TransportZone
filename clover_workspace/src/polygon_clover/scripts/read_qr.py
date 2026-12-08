#!/usr/bin/env python3
"""Публикует содержимое QR-кодов, видимых нижней камерой Clover."""

import cv2
import rospy
from cv_bridge import CvBridge, CvBridgeError
from sensor_msgs.msg import Image
from std_msgs.msg import String

try:
    from pyzbar.pyzbar import ZBarSymbol, decode
except (ImportError, OSError):
    decode = None


def read_codes(gray, detector):
    """Декодирует QR-коды контейнеров из изображения камеры.

    :param gray: Одноканальный восьмибитный кадр OpenCV.
    :param detector: Экземпляр cv2.QRCodeDetector для систем без ZBar.
    :returns: Список распознанных строк. Пустой список означает, что кодов не прочитано.
    """
    if decode is not None:
        return [code.data.decode("utf-8", errors="replace")
                for code in decode(gray, symbols=[ZBarSymbol.QRCODE])]
    if hasattr(detector, "detectAndDecodeMulti"):
        found, values, _, _ = detector.detectAndDecodeMulti(gray)
        if found and any(values):
            return [value for value in values if value]
    # В OpenCV 4.2 из ROS Noetic доступен детектор одного кода.
    value, _, _ = detector.detectAndDecode(gray)
    return [value] if value else []


def publish_codes(message, context):
    """Читает QR-коды одного кадра и публикует каждую распознанную строку.

    :param message: Кадр main_camera типа sensor_msgs/Image.
    :param context: Конвертер CvBridge, QR-детектор OpenCV и издатель std_msgs/String.
    :returns: None. Строки передаются подписчикам топика qr_reader/codes.
    """
    bridge, detector, publisher = context
    try:
        gray = bridge.imgmsg_to_cv2(message, desired_encoding="mono8")
    except CvBridgeError as error:
        rospy.logwarn_throttle(5, str(error))
        return
    for value in read_codes(gray, detector):
        publisher.publish(value)


def main():
    """Подписывается на кадры камеры. Аргументов нет, возвращает None при остановке ROS."""
    rospy.init_node("qr_reader")
    publisher = rospy.Publisher("~codes", String, queue_size=10)
    # В буфер подписки должен помещаться целый цветной кадр (5,76 МБ).
    rospy.Subscriber("main_camera/image_raw_throttled", Image, publish_codes,
                     callback_args=(CvBridge(), cv2.QRCodeDetector(), publisher),
                     queue_size=1, buff_size=2**23)
    rospy.spin()


if __name__ == "__main__":
    main()
