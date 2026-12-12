import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


class JointStateAdapter(Node):

    def __init__(self):
        super().__init__('joint_state_adapter')

        self.mapping = {
            'waist': 'phantomx_pincher_arm_shoulder_pan_joint',
            'shoulder': 'phantomx_pincher_arm_shoulder_lift_joint',
            'elbow': 'phantomx_pincher_arm_elbow_flex_joint',
            'wrist': 'phantomx_pincher_arm_wrist_flex_joint',
        }

        self.pub = self.create_publisher(
            JointState,
            '/joint_states',
            10
        )

        self.sub = self.create_subscription(
            JointState,
            '/pincher/joint_states_raw',
            self.callback,
            10
        )

        self.get_logger().info('Adaptador articular iniciado.')

    def callback(self, msg):

        output = JointState()
        output.header = msg.header

        for name, position in zip(msg.name, msg.position):

            if name in self.mapping:
                output.name.append(self.mapping[name])
                output.position.append(position)

        # Posicion provisional de los dedos
        output.name.append('phantomx_pincher_gripper_finger1_joint')
        output.position.append(0.0084)

        # Articulacion virtual del actuador de la pinza
        output.name.append('phantomx_pincher_gripper_joint')
        output.position.append(0.0)

        self.pub.publish(output)


def main(args=None):

    rclpy.init(args=args)
    node = JointStateAdapter()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()