#Liberrias de robodk
#Recuerden instalar las librerias "pip install RoboDK" y "pip install Pyro4"
from robodk.robolink import * 
from robodk.robomath import *  
import numpy as np
import time

RDK = Robolink()
robot = RDK.Item('UR3e') #Nombre del robot
gripper = RDK.Item('Gripper') #Nombre del gripper acoplado
robot_inicio = RDK.Item('UR3e_Inicio')

#Escenario 2
Home = [5,-112,-94,-64,90,0]
goal = [125,-96,-112,-60,90,0]

open = [50, 0, 0, 0, 0, 0]
close = [0, 0, 0, 0, 0, 0]

#Limites de velocidad y aceleracion
gripper.setSpeedJoints(10)
gripper.setAccelerationJoints(10)
robot.setSpeedJoints(10)
robot.setAcceleration(10)

#Mandar el robot a Home
#Home es su posicion inicial
robot.setJoints(Home)
robot_inicio.setJoints(goal)

# Funcion para realizar la cinematica directa, la funcion te retorna los valores de x, y, z respectivamente en una lista
def CD(conf): # conf = [q1,q2,q3,q4,q5,q6]
    pose = robot.SolveFK(conf)
    xyz = pose.Pos()
    return round(xyz[0], 3), round(xyz[1], 3), round(xyz[2], 3)

#Verificador de colisión
def collition(j1,j2):
    col = robot.MoveJ_Test(j1, j2)
    if col != 0:
        return True
    return False

#Funcion para verificar una trayectoria
def VerEjc(tra): #tra = trayectoria a ejecutar([[q1,q2,q3...q6], [q1,q2,q3...q6], [q1,q2,q3...q6]........[q1,q2,q3...q6]])
    for i in range(len(tra)-1):
        p1 = tra[i]
        p2 = tra[i+1]
        com = collition(p1, p2)
        time.sleep(2)
        print("--------------------------------------")
        if com != 0:
            print('\033[91m'+"COLICION DETECTADA\n"+'\033[0m'+"La trayectoria de:\n",p1,"\n",p2, "\nes invalida")
            a = True
            break
        else:
            print("La trayectoria de:\n",p1,"\n",p2, "\nes correcta")
            a = False

    #Ejecucion de trayectoria valida
    if a == False:
        robot.setJoints(Home)
        print("EJECUTANDO TRAYECTORIA...")
        time.sleep(5)
        for i in range(len(tra)):
            robot.MoveJ(tra[i])   

#Funcion para verificar si existe colision entre 2 configuraciones articulares 
def VerPun(p1,p2): #P1 = Configuracion actual(i), P2 = Siguiente configuracion(i+1)
    com = collition(p1, p2)
    time.sleep(2)
    print("--------------------------------------")
    if com != 0:
        print ('\033[91m'+"COLICION DETECTADA\n"+'\033[0m'+"La trayectoria de:\n",p1,"\n",p2, "\nes invalida")
        robot.setJoints(p1)
        return (True)
    else:
        print ("La trayectoria de:\n",p1,"\n",p2, "\nes correcta")
        return (False)
         # retrieve the Target item

def Ver1Pun(p):
    p1 = p
    p2 = [p[0],p[1],p[2],p[3],p[4],p[5]+0.01]
    com = collition(p1,p2)
    print("--------------------------------------")
    if com != 0:
        print ('\033[91m'+"COLICION DETECTADA\n"+'\033[0m'+"La trayectoria de:\n",p1,"\n",p2, "\nes invalida")
        robot.setJoints(p1)
        return (True)
    else:
        print ("La trayectoria de:\n",p1,"\n",p2, "\nes correcta")
        return (False)
       

#----------------------------------------------------------------------------------------------------------------
#Programa principal

'''
VerEjec valida la trayecria dada y la ejecuta en caso de no tener colisiones.
Esta debe de ser mandada mediante una lista de listas, ejemplo:
Trayectoria = [[0,-90,-90,-90,90,0],[-98,-93,-108,-68,90,0]]
'''
#VerEjc(Trayectoria)

'''
VerPun valida la trayectoria entre 2 puntos, los cuales deben de ser proporcionados de la siguiente manera:
p1 = [0,-90,-90,-90,90,0]   p2 = [-98,-93,-108,-68,90,0]
'''
#VerPun(p1, p2)

'''
CD es una funcion que retorna el punto (x, y, z) con una configuracion de articulaciones, el cual debe de ser proporcionados de la siguiente manera:
punto_a = [0,-90,-90,-90,90,0]
'''
#CD(punto_a)


class EvitadorObstaculosModificado:
    def __init__(self, robot, distancia_seguridad=50, max_intentos=15):
        self.robot = robot
        self.distancia_seguridad = distancia_seguridad
        self.max_intentos = max_intentos

        # Direcciones de escape con combinaciones de joints (movimientos más pequeños)
        self.direcciones_escape_normal = [
            [1, 0, 0, 0, 0, 0],     # Joint 1
            [0, 1, 0, 0, 0, 0],     # Joint 2
            [0, 0, 1, 0, 0, 0],     # Joint 3
            [0, 0, 0, 1, 0, 0],     # Joint 4
            [0, 0, 0, 0, 1, 0],     # Joint 5
            [0, 0, 0, 0, 0, 1],     # Joint 6
            [1, 1, 0, 0, 0, 0],     # Joints 1+2
            [0, 1, 1, 0, 0, 0],     # Joints 2+3
            [1, 0, 1, 0, 0, 0],     # Joints 1+3
        ]
        
        # Direcciones de escape para movimientos finos (cerca del goal)
        self.direcciones_escape_fino = [
            [0.2, 0, 0, 0, 0, 0],    # Pequeño movimiento Joint 1
            [0, 0.2, 0, 0, 0, 0],    # Pequeño movimiento Joint 2
            [0, 0, 0.2, 0, 0, 0],    # Pequeño movimiento Joint 3
            [0, 0, 0, 0.2, 0, 0],    # Pequeño movimiento Joint 4
            [0, 0, 0, 0, 0.2, 0],    # Pequeño movimiento Joint 5
            [-0.2, 0, 0, 0, 0, 0],   # Pequeño movimiento negativo Joint 1
            [0, -0.2, 0, 0, 0, 0],   # Pequeño movimiento negativo Joint 2
            [0, 0, -0.2, 0, 0, 0],   # Pequeño movimiento negativo Joint 3
            [0.2, 0.2, 0, 0, 0, 0],  # Pequeña combinación Joints 1+2
            [0, 0.2, 0.2, 0, 0, 0],  # Pequeña combinación Joints 2+3
        ]

        self.limites = [
            [-360, 360],   # Joint 1
            [-360, 360],   # Joint 2 
            [-360, 360],   # Joint 3
            [-360, 360],   # Joint 4
            [-360, 360],   # Joint 5
            [-360, 360]    # Joint 6
        ]

    def _calcular_distancia_cartesiana(self, config1, config2):
        """Calcula la distancia cartesiana usando la función CD"""
        try:
            pos1 = CD(config1)
            pos2 = CD(config2)
            
            dx = pos1[0] - pos2[0]
            dy = pos1[1] - pos2[1]
            dz = pos1[2] - pos2[2]
            
            return np.sqrt(dx*dx + dy*dy + dz*dz)
        except:
            return float('inf')

    def _esta_cerca_del_goal(self, config_actual, config_objetivo, umbral=100):
        """Determina si estamos cerca del objetivo"""
        distancia = self._calcular_distancia_cartesiana(config_actual, config_objetivo)
        return distancia < umbral

    def _generar_punto_retraccion(self, config_actual, distancia_retraccion=10):
        """Genera un punto de retracción moviendo la cabeza hacia atrás"""
        # Obtener la posición actual en el espacio cartesiano
        pos_actual = CD(config_actual)
        
        # Crear una configuración ligeramente retraída
        config_retraida = config_actual.copy()
        # Modificar joint 4 (muñeca) y joint 5 (rotación) para retracción
        config_retraida[3] += distancia_retraccion  # Retraer la muñeca
        config_retraida[4] -= distancia_retraccion/2  # Ajustar rotación
        
        return config_retraida

    def _intento_insercion_final(self, config_actual, config_objetivo):
        """Realiza un intento de inserción final con retracción"""
        # 1. Generar punto de retracción
        config_retraida = self._generar_punto_retraccion(config_actual)
        
        # 2. Verificar si podemos movernos al punto de retracción
        if not VerPun(config_actual, config_retraida):
            # 3. Generar puntos intermedios para la inserción final
            puntos_insercion = []
            num_pasos = 5  # Dividir el movimiento en 5 pasos pequeños
            
            for i in range(1, num_pasos + 1):
                t = i / num_pasos
                config_intermedia = [
                    config_retraida[j] + (config_objetivo[j] - config_retraida[j]) * t
                    for j in range(len(config_retraida))
                ]
                puntos_insercion.append(config_intermedia)
            
            return [config_retraida] + puntos_insercion
            
        return None
        

    def _funcion_suavizado(self, t):
        """Función de suavizado para interpolación"""
        return 0.5 * (1 - np.cos(np.pi * t))
    
    def _interpolar_configuracion(self, config1, config2, t):
        """Interpolación suavizada entre configuraciones"""
        return [c1 + (c2 - c1) * self._funcion_suavizado(t) for c1, c2 in zip(config1, config2)]
    
    def encontrar_punto_escape(self, config_actual, config_objetivo):
        """Encuentra punto alternativo cuando hay colisión, con movimientos más finos cerca del goal"""
        mejor_config = None
        menor_distancia = float('inf')
        
        distancia_base = self._calcular_distancia_cartesiana(config_actual, config_objetivo)
        # Ajusta las magnitudes según la distancia al objetivo
        cerca_del_goal = self._esta_cerca_del_goal(config_actual, config_objetivo)
        
        if cerca_del_goal:
            magnitudes = [distancia_base * factor for factor in [0.05, 0.1, 0.15, 0.2]]
            direcciones = self.direcciones_escape_fino
        else:
            magnitudes = [distancia_base * factor for factor in [0.1, 0.2, 0.3, 0.4]]
            direcciones = self.direcciones_escape_normal
        for direccion in direcciones:
            for magnitud in magnitudes:
                config_candidata = [
                    c + d * magnitud
                    for c, d in zip(config_actual, direccion)
                ]
                
                if not self._dentro_limites(config_candidata):
                    continue
                    
                if not VerPun(config_actual, config_candidata):
                    distancia = self._calcular_distancia_cartesiana(
                        config_candidata, config_objetivo
                    )
                    
                    if distancia < menor_distancia:
                        menor_distancia = distancia
                        mejor_config = config_candidata
        
        return mejor_config
    
    def _dentro_limites(self, config):
        """Verifica si una configuración está dentro de límites"""
        return all(
            limite_inf <= valor <= limite_sup 
            for valor, (limite_inf, limite_sup) in zip(config, self.limites)
        )
    
    def planificar_trayectoria(self, trayectoria):
        """Planifica trayectoria segura usando puntos intermedios"""
        trayectoria_segura = [trayectoria[0]]
        intentos_totales = 0
        
        for i in range(len(trayectoria) - 1):
            punto_actual = trayectoria_segura[-1]
            punto_objetivo = trayectoria[i + 1]
            
            # Si es el último movimiento hacia el goal, intentar estrategia de inserción
            es_ultimo_movimiento = (i == len(trayectoria) - 2) and self._esta_cerca_del_goal(punto_actual, punto_objetivo)
            
            if es_ultimo_movimiento:
                print("Iniciando secuencia de inserción final...")
                robot.setSpeedJoints(1)  # Velocidad muy baja para inserción
                robot.setAcceleration(1)
                
                puntos_insercion = self._intento_insercion_final(punto_actual, punto_objetivo)
                if puntos_insercion:
                    trayectoria_segura.extend(puntos_insercion)
                    continue
            
            # Ajustamos la velocidad según la proximidad al goal
            if self._esta_cerca_del_goal(punto_actual, goal):
                robot.setSpeedJoints(2)
                robot.setAcceleration(2)
            else:
                robot.setSpeedJoints(5)
                robot.setAcceleration(5)
            
            if VerPun(punto_actual, punto_objetivo):
                intentos = 0
                puntos_intermedios = []
                
                while intentos < self.max_intentos:
                    punto_escape = self.encontrar_punto_escape(
                        punto_actual, punto_objetivo
                    )
                    
                    if punto_escape is not None:
                        if not VerPun(punto_escape, punto_objetivo):
                            puntos_intermedios.append(punto_escape)
                            trayectoria_segura.extend(puntos_intermedios)
                            trayectoria_segura.append(punto_objetivo)
                            break
                        else:
                            puntos_intermedios.append(punto_escape)
                            punto_actual = punto_escape
                    
                    intentos += 1
                    intentos_totales += 1
                    
                    if intentos_totales >= self.max_intentos * 3:
                        raise Exception(
                            f"No se pudo encontrar un camino seguro después de {intentos_totales} intentos"
                        )
            else:
                trayectoria_segura.append(punto_objetivo)
        
        return trayectoria_segura

def verificar_punto(punto, nombre):
    """Verifica si un punto dado está en colisión."""
    print(f"Verificando si el punto '{nombre}' está en colisión...")
    if Ver1Pun(punto):
        print(f'\033[91mEl punto "{nombre}" está en colisión. No se puede proceder.\033[0m')
        return False
    print(f"El punto '{nombre}' es válido. Procediendo...")
    return True

def ejecutar_con_evitacion_obstaculos():
    RDK = Robolink()
    robot = RDK.Item('UR3e5')
    
    # Configurar velocidad y aceleración
    robot.setSpeedJoints(10)
    robot.setAcceleration(10)
    
    # Crear instancia del evitador de obstáculos
    evitador = EvitadorObstaculosModificado(robot, max_intentos=15)
    
    # Verificar si los puntos Home y goal están en colisión
    if not verificar_punto(Home, "Home"):
        return  # Termina la ejecución si Home no es válido
    if not verificar_punto(goal, "Goal"):
        return  # Termina la ejecución si Goal no es válido
     
    # Definimos puntos intermedios para ayudar en la salida
    punto_intermedio1 = [0, -90, -45, 0, 90, 0]  # Primero levantamos el brazo
    punto_intermedio2 = [-90, -90, -45, -45, 90, 0]  # Luego rotamos
    
    trayectoria = [Home, punto_intermedio1, punto_intermedio2, goal]
    
    try:
        print("Planificando trayectoria segura...")
        trayectoria_segura = evitador.planificar_trayectoria(trayectoria)
        print(f"Trayectoria planificada con {len(trayectoria_segura)} puntos")
        VerEjc(trayectoria_segura)
        
    except Exception as e:
        print(f"Error durante la ejecución: {e}")

if __name__ == "__main__":
    ejecutar_con_evitacion_obstaculos()
