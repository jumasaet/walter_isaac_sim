import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import math
import threading
import time

class RoutineController(Node):
    def __init__(self):
        super().__init__('routine_controller')
        self.publisher_ = self.create_publisher(JointState, '/joint_command', 10)
        
        # Frecuencia rápida (50 Hz) para que la transición sea súper suave
        self.dt = 0.02
        self.timer = self.create_timer(self.dt, self.timer_callback)

        self.joint_names = [
            'left_joint_1', 'left_joint_2', 'left_joint_3',
            'right_joint_1', 'right_joint_2', 'right_joint_3'
        ]

        # Posiciones actuales y objetivos en grados
        self.current_pos = {name: 0.0 for name in self.joint_names}
        self.target_pos = {name: 0.0 for name in self.joint_names}
        
        # Velocidad del movimiento (grados por segundo). Menor = más natural/lento
        self.speed = 45.0 

    def timer_callback(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.joint_names
        
        positions_rad = []
        
        # Lógica de interpolación: avanza un "pasito" hacia el objetivo cada 0.02 segundos
        for name in self.joint_names:
            diff = self.target_pos[name] - self.current_pos[name]
            step = self.speed * self.dt
            
            if abs(diff) <= step:
                self.current_pos[name] = self.target_pos[name]
            else:
                self.current_pos[name] += math.copysign(step, diff)
                
            # Agrega al mensaje convertido en radianes
            positions_rad.append(math.radians(self.current_pos[name]))
            
        msg.position = positions_rad
        self.publisher_.publish(msg)

    def set_target(self, target_dict):
        """Actualiza el objetivo al que los motores deben moverse suavemente."""
        for k, v in target_dict.items():
            if k in self.target_pos:
                self.target_pos[k] = float(v)

    def wait_for_target(self):
        """Detiene la rutina hasta que el robot llegue a la posición."""
        while rclpy.ok():
            diffs = [abs(self.target_pos[k] - self.current_pos[k]) for k in self.joint_names]
            if max(diffs) < 1.0:  # Si todos los motores están a menos de 1 grado del objetivo
                break
            time.sleep(0.1)


# --- FUNCIONES DE RUTINA ---

def saludo_izquierdo(node):
    print("\n[Rutina] Preparando brazo izquierdo...")
    pose_base = {
        'left_joint_1' : 90.0, 'left_joint_2' : -90.0, 'left_joint_3' : -45.0,
        'right_joint_1': 0.0,  'right_joint_2': 0.0,   'right_joint_3': 0.0
    }
    node.set_target(pose_base)
    node.wait_for_target() # Espera a que termine de levantar el brazo
    
    print("[Rutina] Saludando...")
    for _ in range(3): # Repite el movimiento de saludo 3 veces
        pose_wave = pose_base.copy()
        
        # Movimiento hacia abajo
        pose_wave['left_joint_3'] = -135.0
        node.set_target(pose_wave)
        node.wait_for_target()
        
        # Movimiento hacia arriba
        pose_wave['left_joint_3'] = -45.0
        node.set_target(pose_wave)
        node.wait_for_target()

    print("[Rutina] Volviendo a neutral...")
    node.set_target({name: 0.0 for name in node.joint_names})
    node.wait_for_target()


def saludo_derecho(node):
    print("\n[Rutina] Preparando brazo derecho...")
    # Asumiendo que las articulaciones derechas usan los mismos ángulos para subir el brazo
    # Nota: Dependiendo de tu URDF, algunos valores podrían necesitar invertirse (ej. -90 en vez de 90)
    pose_base = {
        'left_joint_1' : 0.0,  'left_joint_2' : 0.0,   'left_joint_3' : 0.0,
        'right_joint_1': 90.0, 'right_joint_2': -90.0, 'right_joint_3': -45.0
    }
    node.set_target(pose_base)
    node.wait_for_target()
    
    print("[Rutina] Saludando...")
    for _ in range(3):
        pose_wave = pose_base.copy()
        
        pose_wave['right_joint_3'] = -135.0
        node.set_target(pose_wave)
        node.wait_for_target()
        
        pose_wave['right_joint_3'] = -45.0
        node.set_target(pose_wave)
        node.wait_for_target()

    print("[Rutina] Volviendo a neutral...")
    node.set_target({name: 0.0 for name in node.joint_names})
    node.wait_for_target()


# --- MENÚ INTERACTIVO EN LA TERMINAL ---

def menu_loop(node):
    while rclpy.ok():
        print("\n" + "="*30)
        print("🤖 MENÚ DE RUTINAS DE WALTER")
        print("="*30)
        print("1. Saludo con mano izquierda")
        print("2. Saludo con mano derecha")
        print("3. Forzar Posición Neutral (0 grados)")
        print("4. Salir")
        print("="*30)
        
        opcion = input("Elige una opción (1-4): ")
        
        if opcion == '1':
            saludo_izquierdo(node)
        elif opcion == '2':
            saludo_derecho(node)
        elif opcion == '3':
            print("\n[Rutina] Volviendo suavemente a neutral...")
            node.set_target({name: 0.0 for name in node.joint_names})
            node.wait_for_target()
        elif opcion == '4':
            print("\nCerrando control. ¡Hasta luego!")
            rclpy.shutdown()
            break
        else:
            print("\n⚠️ Opción no válida. Intenta de nuevo.")

def main(args=None):
    rclpy.init(args=args)
    node = RoutineController()
    
    # Arrancamos rclpy.spin en un hilo en segundo plano
    # Así, ROS 2 actualiza posiciones mientras la terminal se queda esperando el input()
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()
    
    try:
        menu_loop(node)
    except KeyboardInterrupt:
        print("\nInterrupción detectada. Cerrando...")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()