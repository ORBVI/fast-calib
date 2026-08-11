#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
record_calib_data_fisheye.py  —  为 FAST-Calib(TS 鱼眼模型)录制单场景标定数据 (ROS1)

它会同时:
  1) 把 /livox/lidar (Mid360 点云) 录进一个 .bag,持续 DURATION 秒
     —— 静止采集多帧可让 Mid360 点云更稠密,圆孔提取更稳。
  2) 抓取一帧鱼眼 mjpeg 压缩图存成 .jpg
     —— 注意:必须是【原始鱼眼图】,不要矫正/缩放,否则与 TS 内参不符。

与原 record_calib_data.py 的区别:
  - 按相机名自动选择 mjpeg topic: cam0=/rk_cam/3/mjpeg,
    cam1=/rk_cam/2/mjpeg, cam2=/rk_cam/4/mjpeg, cam3=/rk_cam/5/mjpeg;
  - 自动探测图像类型 (Image / CompressedImage),无需手动改 USE_COMPRESSED;
  - 若装了 cv_bridge 则优先用它解码(兼容 bayer/yuv 等更多 encoding),否则回退手动解码。

用法:
    # 标定板摆好(用 TS 模型可放到 LiDAR 上方/鱼眼边缘)、场景保持静止,然后:
    python3 record_calib_data_fisheye.py --camera cam1 --name cam1_scene1 --duration 5

输出 (默认到 ./calib_data/ ):
    calib_data/scene1.bag   <- 喂给 qr_params.yaml 的 bag_path
    calib_data/scene1.jpg   <- 喂给 qr_params.yaml 的 image_path
                                (记得把 qr_params.yaml 切到这一路相机的 TS 参数)
"""

import os
import argparse
import rospy
import rosbag
from sensor_msgs.msg import Image, CompressedImage
from rospy import AnyMsg          # 用 AnyMsg 录点云,免去 PointCloud2 / CustomMsg 类型烦恼
import numpy as np
import cv2

LIDAR_TOPIC = "/livox/lidar"
CAMERA_TOPICS = {
    "cam0": "/rk_cam/3/mjpeg",
    "cam1": "/rk_cam/2/mjpeg",
    "cam2": "/rk_cam/4/mjpeg",
    "cam3": "/rk_cam/5/mjpeg",
}
IMAGE_TOPIC = CAMERA_TOPICS["cam0"]   # 默认录 cam0

# 可选: cv_bridge 优先(兼容 bayer / yuv 等更多 encoding),没有就手动解码
try:
    from cv_bridge import CvBridge
    _BRIDGE = CvBridge()
except Exception:
    _BRIDGE = None


def imgmsg_to_bgr(msg):
    """把 sensor_msgs/Image 转成 BGR。优先 cv_bridge,回退到手动解码。"""
    if _BRIDGE is not None:
        return _BRIDGE.imgmsg_to_cv2(msg, desired_encoding="bgr8")

    enc = msg.encoding.lower()
    buf = np.frombuffer(msg.data, dtype=np.uint8)
    if enc in ("bgr8", "rgb8"):
        img = buf.reshape(msg.height, msg.step)[:, :msg.width * 3]
        img = img.reshape(msg.height, msg.width, 3)
        if enc == "rgb8":
            img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
        return img
    if enc in ("mono8", "8uc1"):
        img = buf.reshape(msg.height, msg.step)[:, :msg.width]
        return img.reshape(msg.height, msg.width)
    if enc in ("bgra8", "rgba8"):
        img = buf.reshape(msg.height, msg.step)[:, :msg.width * 4]
        img = img.reshape(msg.height, msg.width, 4)
        code = cv2.COLOR_RGBA2BGR if enc == "rgba8" else cv2.COLOR_BGRA2BGR
        return cv2.cvtColor(img, code)
    raise ValueError("不支持的 encoding: %s (建议安装 cv_bridge)" % msg.encoding)


def detect_image_type(topic, forced="auto", wait=3.0):
    """返回 (msg_class, is_compressed)。forced 可为 auto / raw / compressed。
    auto 时向 master 查该话题实际类型,最多等 wait 秒(等发布者起来)。"""
    if forced == "raw":
        return Image, False
    if forced == "compressed":
        return CompressedImage, True

    deadline = rospy.Time.now() + rospy.Duration(wait)
    while rospy.Time.now() < deadline and not rospy.is_shutdown():
        try:
            for t, ttype in rospy.get_published_topics():
                if t == topic:
                    if ttype.endswith("CompressedImage"):
                        rospy.loginfo("探测到 %s 为 CompressedImage", topic)
                        return CompressedImage, True
                    if ttype.endswith("Image"):
                        rospy.loginfo("探测到 %s 为 Image", topic)
                        return Image, False
                    rospy.logwarn("%s 类型为 %s,非图像类型", topic, ttype)
        except Exception as e:
            rospy.logwarn_throttle(1.0, "话题类型探测失败: %s", str(e))
        rospy.sleep(0.2)

    rospy.logwarn("未探测到 %s(尚未发布?),默认按 Image 处理;"
                  "若为压缩图请加 --img-type compressed", topic)
    return Image, False


class Recorder:
    def __init__(self, name, duration, out_dir, image_topic, img_class, is_compressed):
        self.duration = duration
        self.image_topic = image_topic
        self.is_compressed = is_compressed
        self.bag_path = os.path.join(out_dir, name + ".bag")
        self.jpg_path = os.path.join(out_dir, name + ".jpg")
        self.latest_image = None
        self.image_count = 0
        self.cloud_count = 0

        os.makedirs(out_dir, exist_ok=True)
        self.bag = rosbag.Bag(self.bag_path, 'w')

        # 点云: 用 AnyMsg 原样写入 bag,不关心具体消息类型
        self.sub_lidar = rospy.Subscriber(
            LIDAR_TOPIC, AnyMsg, self.lidar_cb, queue_size=200)
        # 图像: 解码后留最新一帧,结束时存 jpg
        self.sub_image = rospy.Subscriber(
            image_topic, img_class, self.image_cb, queue_size=5)

        rospy.loginfo("开始录制 %.1f 秒... 保持场景静止", duration)
        self.t0 = rospy.Time.now()

    def lidar_cb(self, msg):
        # 关键: 必须带上 connection_header, 否则 bag 里类型会变成 '*',
        # 导致 FAST-Calib 按 PointCloud2 / CustomMsg 查询时读到 0 点。
        self.bag.write(LIDAR_TOPIC, msg, rospy.Time.now(),
                       connection_header=msg._connection_header)
        self.cloud_count += 1

    def image_cb(self, msg):
        try:
            if self.is_compressed:
                buf = np.frombuffer(msg.data, dtype=np.uint8)
                self.latest_image = cv2.imdecode(buf, cv2.IMREAD_COLOR)
                if self.latest_image is None:
                    raise ValueError("CompressedImage 解码失败(format=%s)" %
                                     getattr(msg, "format", "unknown"))
            else:
                self.latest_image = imgmsg_to_bgr(msg)
            self.image_count += 1
        except Exception as e:
            rospy.logwarn_throttle(2.0, "图像解码失败: %s", str(e))

    def spin(self):
        rate = rospy.Rate(50)
        while not rospy.is_shutdown():
            if (rospy.Time.now() - self.t0).to_sec() >= self.duration:
                break
            rate.sleep()
        self.finish()

    def finish(self):
        self.sub_lidar.unregister()
        self.sub_image.unregister()
        self.bag.close()
        rospy.loginfo("点云已录入 %s (%d 帧)", self.bag_path, self.cloud_count)

        if self.latest_image is not None:
            cv2.imwrite(self.jpg_path, self.latest_image)
            h, w = self.latest_image.shape[:2]
            rospy.loginfo("图像已保存 %s (%dx%d, 共收到 %d 帧)",
                          self.jpg_path, w, h, self.image_count)
            rospy.loginfo("提醒: 确认这是原始鱼眼分辨率(应为 1280x1080),"
                          "并把 qr_params.yaml 切到对应相机的 TS 参数")
        else:
            rospy.logerr("没收到任何 %s 图像!检查 topic 名 / 类型 (--img-type)", self.image_topic)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--camera", choices=sorted(CAMERA_TOPICS.keys()), default="cam0",
                    help="选择相机并自动使用对应 mjpeg topic")
    ap.add_argument("--name", default="scene1", help="输出文件名(不含扩展名)")
    ap.add_argument("--duration", type=float, default=5.0, help="录制时长(秒)")
    ap.add_argument("--out", default="./calib_data", help="输出目录")
    ap.add_argument("--image-topic", default=None,
                    help="鱼眼图像话题；设置后会覆盖 --camera 的默认映射")
    ap.add_argument("--img-type", choices=["auto", "raw", "compressed"], default="auto",
                    help="图像消息类型(默认 auto 自动探测)")
    args, _ = ap.parse_known_args()

    rospy.init_node("fast_calib_recorder_fisheye", anonymous=True)
    image_topic = args.image_topic or CAMERA_TOPICS[args.camera]
    rospy.loginfo("使用 %s -> %s", args.camera, image_topic)
    img_class, is_compressed = detect_image_type(image_topic, args.img_type)
    rec = Recorder(args.name, args.duration, args.out,
                   image_topic, img_class, is_compressed)
    rec.spin()


if __name__ == "__main__":
    main()
