import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import math
import time

class WalterArmMover(Node):
    def __init__(self):
        super().__init__('walter_arm_mover')
        # Publicador apuntando al tópico que creaste en el Action Graph
        self.publisher_ = self.create_publisher(JointState, '/joint_command', 10)
        
        # Frecuencia de publicación (10 Hz)
        timer_period = 0.1  
        self.timer = self.create_timer(timer_period, self.timer_callback)
        self.start_time = time.time()
        
        # Nombres exactos de las articulaciones de los brazos según tu URDF
        self.joint_names = [
            'left_joint_1', 'left_joint_2', 'left_joint_3',
            'right_joint_1', 'right_joint_2', 'right_joint_3'
        ]

    def timer_callback(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.joint_names
        
        # Calcular un movimiento oscilatorio usando la función seno
        elapsed_time = time.time() - self.start_time
        
        # Multiplicamos por 1.0 para que el rango sea de -1 a 1 radián. 
        # Puedes ajustar este valor si quieres un rango de movimiento más amplio o más corto.
        oscillation = math.sin(elapsed_time) * 1.0  
        
        # Asignar la misma posición oscilatoria a todos los motores para la prueba
        msg.position = [oscillation for _ in self.joint_names]
        
        # Publicar el mensaje
        self.publisher_.publish(msg)
        self.get_logger().info(f'Publicando posición: {oscillation:.2f} radianes')

def main(args=None):
    rclpy.init(args=args)
    node = WalterArmMover()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()