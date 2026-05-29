import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist
from cv_bridge import CvBridge
from ultralytics import YOLO
import time


class LaneYOLO(Node):
    def __init__(self):
        super().__init__('lane_yolo')

        self.bridge = CvBridge()
        self.model = YOLO("src/eo_sim/yolo/serit.pt")
        self.durak_model = YOLO("src/eo_sim/yolo/durak_best.pt")
        self.durak_state = "drive"
        self.durak_stop_until = 0.0
        self.durak_done = False

        self.maneuver_start = 0.0

        self.prev_target = None
        self.prev_error = 0.0
        self.lane_width = 330.0
        self.right_offset = 45.0

        self.max_speed = 1.20
        self.min_speed = 0.35

        self.kp = 0.0022
        self.kd = 0.0012
        self.max_angular = 0.42

        self.sub = self.create_subscription(
            Image,
            '/front_camera_serit',
            self.callback,
            10
        )

        self.pub = self.create_publisher(Twist, '/car/cmd_vel', 10)

    def clamp(self, v, lo, hi):
        return max(lo, min(hi, v))

    def callback(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')

        # DURAK tabelası kontrolü
        now = time.time()

        if self.durak_state == "maneuver":
            t = now - self.maneuver_start

            out = Twist()

            # 0 - 5 sn: düz ilerle
            if t < 23.0:
                out.linear.x = 0.75
                out.angular.z = 0.0

            # 5 - 6.5 sn: sağa kır, durağa yaklaş
            elif t < 27.5:
                out.linear.x = 0.55
                out.angular.z = -0.85

            # 6.5 - 8.5 sn: sola kır, aracı düzelt
            elif t < 33.5:
                out.linear.x = 0.45
                out.angular.z = 0.85

            # 8.5 - 11.5 sn: durakta bekle
            elif t < 42.5:
                out.linear.x = 0.0
                out.angular.z = 0.0

            # 11.5 - 14.5 sn: sola kırılarak çık
            elif t < 47.0:
                out.linear.x = 0.55
                out.angular.z = 0.85

            # 14.5 - 16.5 sn: sağa kır, şeride paralel dön
            elif t < 50.0:
                out.linear.x = 0.55
                out.angular.z = -0.85

            # 16.5 - 17.5 sn: direksiyonu sıfırla, düz git
            elif t < 53.0:
                out.linear.x = 0.60
                out.angular.z = 0.0

            # manevra bitti, şerit takibe dön
            else:
                self.durak_state = "drive"
                self.durak_done = True
                out.linear.x = 0.4
                out.angular.z = 0.0
                print("Durak manevrası bitti: şerit takibe dönüyor.")

            self.pub.publish(out)
            return

        if self.durak_state == "stop":
            out = Twist()
            out.linear.x = 0.0
            out.angular.z = 0.0
            self.pub.publish(out)

            if now >= self.durak_stop_until:
                self.durak_state = "drive"
                self.durak_done = True
            return

        if not self.durak_done:
            durak_results = self.durak_model(frame, conf=0.55, verbose=False)

            for dr in durak_results:
                for box in dr.boxes:
                    x1, y1, x2, y2 = box.xyxy[0].cpu().numpy()
                    area = (x2 - x1) * (y2 - y1)

                    # Tabela yeterince yaklaştıysa dur
                    if area > 4500:
                        self.durak_state = "maneuver"
                        self.maneuver_start = now
                        print("DURAK görüldü: durak manevrası başlıyor.")
                        return
        h, w, _ = frame.shape
        image_center = w / 2

        results = self.model(frame, conf=0.35, verbose=False)

        dashed_left = []   # KCIZGI
        solid_right = []   # CIZGI

        roi_y_min = h * 0.45

        for r in results:
            for box in r.boxes:
                cls = int(box.cls[0].cpu().numpy())
                x1, y1, x2, y2 = box.xyxy[0].cpu().numpy()

                cx = (x1 + x2) / 2
                cy = (y1 + y2) / 2

                if cy < roi_y_min:
                    continue

                weight = cy / h

                # 1 = KCIZGI, kesikli çizgi. Şeridin sol sınırı gibi kullan.
                if cls == 1 and cx < image_center:
                    dashed_left.append((cx, weight))

                # 0 = CIZGI, düz çizgi. Şeridin sağ sınırı gibi kullan.
                if cls == 0 and cx > image_center:
                    solid_right.append((cx, weight))

        left = None
        right = None

        if dashed_left:
            dashed_left.sort(key=lambda p: p[1], reverse=True)
            left = dashed_left[0][0]

        if solid_right:
            solid_right.sort(key=lambda p: p[1], reverse=True)
            right = solid_right[0][0]

        if left is not None and right is not None:
            width = right - left

            if 180 < width < 520:
                target = (left + right) / 2
                self.lane_width = 0.95 * self.lane_width + 0.05 * width
            else:
                target = self.prev_target if self.prev_target is not None else image_center

        elif left is not None:
            target = left + self.lane_width / 2

        elif right is not None:
            target = right - self.lane_width / 2

        else:
            target = self.prev_target if self.prev_target is not None else image_center

        if self.prev_target is not None:
            jump = target - self.prev_target
            jump = self.clamp(jump, -60, 60)
            target = self.prev_target + jump
            target = 0.88 * self.prev_target + 0.12 * target

        self.prev_target = target

        target = target + self.right_offset
        error = target - image_center
        d_error = error - self.prev_error
        self.prev_error = error

        angular = -self.kp * error - self.kd * d_error
        angular = self.clamp(angular, -self.max_angular, self.max_angular)

        turn_ratio = abs(angular) / self.max_angular
        speed = self.max_speed - turn_ratio * 0.75
        speed = self.clamp(speed, self.min_speed, self.max_speed)

        out = Twist()
        out.linear.x = speed
        out.angular.z = angular
        self.pub.publish(out)


def main():
    rclpy.init()
    node = LaneYOLO()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
