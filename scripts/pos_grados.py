import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import math

class ControlPosicionGrados(Node):
    def __init__(self):
        super().__init__('control_posicion_grados')
        
        # Publicador apuntando al tópico /joint_command
        self.publisher_ = self.create_publisher(JointState, '/joint_command', 10)
        
        # Frecuencia de publicación (2 Hz - publica cada 0.5 segundos)
        timer_period = 0.5  
        self.timer = self.create_timer(timer_period, self.timer_callback)
        
        # Nombres de las articulaciones según tu URDF
        self.joint_names = [
            'left_joint_1', 'left_joint_2', 'left_joint_3',
            'right_joint_1', 'right_joint_2', 'right_joint_3'
        ]

        # AQUÍ PUEDES CAMBIAR LOS VALORES EN GRADOS
        self.posiciones_en_grados = {
            'left_joint_1' : 90.0,
            'left_joint_2' : -90.0,
            'left_joint_3' : -45.0,
            'right_joint_1': 0.0,
            'right_joint_2': 0.0,
            'right_joint_3': 0.0
        }

    def timer_callback(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.joint_names
        
        # Lista temporal para guardar los valores convertidos a radianes
        posiciones_radianes = []
        
        # Iterar sobre los nombres para mantener el mismo orden en el mensaje
        for joint in self.joint_names:
            grados = self.posiciones_en_grados[joint]
            radianes = math.radians(grados) # ROS 2 necesita radianes bajo el capó
            posiciones_radianes.append(radianes)
            
        msg.position = posiciones_radianes
        
        # Publicar el mensaje a Isaac Sim
        self.publisher_.publish(msg)
        self.get_logger().info('Comando enviado a Isaac Sim')

def main(args=None):
    rclpy.init(args=args)
    node = ControlPosicionGrados()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()