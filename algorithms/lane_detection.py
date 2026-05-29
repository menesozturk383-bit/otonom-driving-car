import os
import sys
import time
import random
import argparse

import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.node import Node

import cv2
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

from ultralytics import YOLO


def parse_arguments():
    parser = argparse.ArgumentParser(description="detect image from topic (gazebo)")
    parser.add_argument("-model", type=str, default="best.pt")
    parser.add_argument("-device", type=str, default="cpu")
    parser.add_argument("-conf_thresold", type=float, default=0.5)
    parser.add_argument("-iou_threshold", type=float, default=0.7)
    parser.add_argument("-enable", type=bool, default=True)
    parser.add_argument("-input_image_topic", type=str, default="/front_camera")
    parser.add_argument("-show_inference_image", type=bool, default=True)
    parser.add_argument("-save", type=bool, default=False)

    args, unknown = parser.parse_known_args()
    return args


class SeritTespit(Node):

    def __init__(self):
        super().__init__("serittespit")
        self.args = parse_arguments()

        self._clas_to_color = {}
        self.cv_bridge = CvBridge()

        self.yolo = YOLO(self.args.model)
        self.yolo.fuse()
        print(f"{self.args.device=}")
        self.yolo.to(self.args.device)

        self._infer_pub = self.create_publisher(Image, "/front_camera/serit", 10)
        self._image_sub = self.create_subscription(
            Image, self.args.input_image_topic, self.image_cb, qos_profile_sensor_data
        )

    def image_cb(self, msg: Image) -> None:
        # if self.args.enable:
        # record start time
        fps_start_t = time.time()
        # convert to cv image & predict
        cv_image = self.cv_bridge.imgmsg_to_cv2(msg)
        image_rgb = cv2.cvtColor(cv_image,cv2.COLOR_BGR2RGB)

        infer_start_t = time.perf_counter()
        results = self.yolo.predict(
            source=image_rgb,
            verbose=False,
            stream=False,
            conf=self.args.conf_thresold,
            iou=self.args.iou_threshold,
            show=self.args.show_inference_image,
            mode="predict",
            save=self.args.save,
        )
        end_time = time.perf_counter()
        # visualize the results on the frame
        annotated_image = results[0].plot()

        fps = 1.0 / (end_time - fps_start_t)
        cv2.putText(
            annotated_image,
            "FPS: {:.2f}".format(fps),
            (10, 30),
            cv2.FONT_HERSHEY_SIMPLEX,
            1,
            (0, 255, 0),
            2,
            cv2.LINE_AA,
        )

        results = results[0].cpu()
        for b in results.boxes:
            label = self.yolo.names[int(b.cls)]
            score = float(b.conf)
            if score < self.args.conf_thresold:
                continue
            # get boxes values
            box = b.xywh[0]
            x_center = float(box[0])
            y_center = float(box[1])
            x_size = float(box[2])
            y_size = float(box[3])
            x_min = round(x_center - x_size / 2.0)
            x_max = round(x_center + x_size / 2.0)
            y_min = round(y_center - y_size / 2.0)
            y_max = round(y_center + y_size / 2.0)
            # draw boxes for debugging
            if label not in self._clas_to_color:
                r = random.randint(0, 255)
                g = random.randint(0, 255)
                b = random.randint(0, 255)
                self._clas_to_color[label] = (r, g, b)
            color = self._clas_to_color[label]

            cv2.rectangle(cv_image, (x_min, y_min), (x_max, y_max), color, 2)
            label = "{} ({:.3f})".format(label, score)
            pos = (x_min + 5, y_min + 25)
            font = cv2.FONT_HERSHEY_SIMPLEX
            cv2.putText(cv_image, label, pos, font, 1, color, 1, cv2.LINE_AA)
            # append msg
        self._infer_pub.publish(
            self.cv_bridge.cv2_to_imgmsg(cv_image, encoding=msg.encoding)
        )


def main(args=None):
    rclpy.init(args=args)
    serit_node = SeritTespit()
    rclpy.spin(serit_node)
    serit_node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
