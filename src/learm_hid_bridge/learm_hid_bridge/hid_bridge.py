import rclpy
from rclpy.node import Node

import glob
import struct
import time

from sensor_msgs.msg import JointState


class LeArmHIDBridge(Node):
    def __init__(self):
        super().__init__('learm_hid_bridge')

        self.get_logger().info("LeArm HID → JointState bridge starting...")

        # publisher
        self.pub = self.create_publisher(JointState, '/joint_states', 10)

        self.hid = None
        self.device = None

        # joint names MUST match your URDF
        self.joint_names = [
            "shoulder_joint",
            "humerus_joint",
            "forearm_joint",
            "wrist_joint",
            "hand_joint"
        ]

        self.timer = self.create_timer(0.05, self.loop)  # 20Hz

    # ----------------------------
    # Auto-detect HID device
    # ----------------------------
    def find_device(self):
        for dev in glob.glob("/dev/hidraw*"):
            try:
                f = open(dev, "rb", buffering=0)
                data = f.read(16)

                if data:
                    self.get_logger().info(f"Using HID device: {dev}")
                    self.device = dev
                    self.hid = f
                    return True

                f.close()
            except Exception:
                continue

        return False

    # ----------------------------
    # Parse HID packet → joints
    # ----------------------------
    def parse_packet(self, data):
        """
        Your device is sending 16-byte packets like:
        ['0x3', '0x3', '0xd', ...]

        We extract meaningful values from bytes 4–13.
        """

        if len(data) < 10:
            return None

        b = list(data)

        # observed structure shows changing mid bytes
        # we map some stable channels:

        try:
            shoulder = b[4]
            humerus  = b[5]
            forearm  = b[6]
            wrist    = b[7]
            hand     = b[8]

            # normalize to radians-ish range
            def norm(x):
                return (x - 128) / 128.0 * 3.14

            return [
                norm(shoulder),
                norm(humerus),
                norm(forearm),
                norm(wrist),
                norm(hand)
            ]

        except Exception:
            return None

    # ----------------------------
    # Main loop
    # ----------------------------
    def loop(self):
        if self.hid is None:
            ok = self.find_device()
            if not ok:
                self.get_logger().error("No HID device found")
            return

        try:
            data = self.hid.read(16)

            if not data:
                return

            joints = self.parse_packet(data)

            if joints is None:
                return

            msg = JointState()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.name = self.joint_names
            msg.position = joints

            self.pub.publish(msg)

        except Exception as e:
            self.get_logger().error(f"HID error: {e}")

            try:
                self.hid.close()
            except:
                pass

            self.hid = None
            self.device = None


def main(args=None):
    rclpy.init(args=args)
    node = LeArmHIDBridge()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
