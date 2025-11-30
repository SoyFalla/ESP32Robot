
# robot_visualizer.py
import numpy as np
from mpl_toolkits.mplot3d import Axes3D

# --- Funciones matemáticas (pueden vivir aquí) ---
def deg2rad(a): return np.deg2rad(a)
def Rz(a): return np.array([[np.cos(a), -np.sin(a), 0, 0],[np.sin(a),  np.cos(a), 0, 0],[0, 0, 1, 0],[0, 0, 0, 1]])
def Ry(a): return np.array([[np.cos(a), 0, np.sin(a), 0],[0, 1, 0, 0],[-np.sin(a), 0, np.cos(a), 0],[0, 0, 0, 1]])
def Rx(a): return np.array([[1, 0, 0, 0],[0, np.cos(a), -np.sin(a), 0],[0, np.sin(a),  np.cos(a), 0],[0, 0, 0, 1]])
def Tz(d): return np.array([[1, 0, 0, 0],[0, 1, 0, 0],[0, 0, 1, d],[0, 0, 0, 1]])

class RobotVisualizer:
    """
    Maneja el cálculo de FK y el dibujo del robot en un
    eje (ax) de Matplotlib.
    """
    
    def __init__(self, ax):
        self.ax = ax
        # Constantes del robot
        self.L1 = 10.01
        self.L2 = 10.0
        self.L3 = 5.7
        self.L4 = 12.92
        self.home_rad = np.pi / 2.0
        self.home_rad_muñeca = np.pi / 4.0 # 45 grados

    def dibujar_robot(self, angulos_deg):
        """
        Dibuja el robot en su eje (ax) con los ángulos dados (en grados).
        """
        angulos_rad = [deg2rad(a) for a in angulos_deg]
        
        try:
            elev = self.ax.elev; azim = self.ax.azim
        except AttributeError:
            elev = 25; azim = 45
            
        t1 = angulos_rad[0] - self.home_rad
        t2 = angulos_rad[1] - self.home_rad
        t3 = angulos_rad[2] - self.home_rad
        t4 = angulos_rad[3] - self.home_rad_muñeca # Offset de 45 grados
        t5 = angulos_rad[4] - self.home_rad # Roll
        
        # --- Cálculo de FK (Corregido con Rz(t5) para Roll) ---
        H_base = Rz(t1) @ Tz(self.L1)
        H_hombro = H_base @ Ry(t2) @ Tz(self.L2)
        H_codo = H_hombro @ Ry(t3) @ Tz(self.L3)
        
        # H_3_5 = Ry(t4) * Rz(t5) * Tz(L4)
        H_muneca_R = H_codo @ Ry(t4)
        H_muneca_Roll = H_muneca_R @ Rz(t5) # Usamos Rz para el Roll
        H_punta = H_muneca_Roll @ Tz(self.L4)
        
        H_efector = H_punta

        p0 = np.array([[0], [0], [0], [1]])
        p_base = H_base @ p0
        p_hombro = H_hombro @ p0
        p_codo = H_codo @ p0
        p_muneca = H_muneca_R @ p0 # Punto de pitch
        p_punta = H_punta @ p0 
        
        # --- Dibujo ---
        self.ax.cla() 
        self.ax.set_xlim(-25, 25); self.ax.set_ylim(-25, 25); self.ax.set_zlim(0, 40) 
        self.ax.set_xlabel('X (Adelante)'); self.ax.set_ylabel('Y (Lado)'); self.ax.set_zlabel('Z (Arriba)')
        self.ax.grid(True); self.ax.view_init(elev=elev, azim=azim)
        
        self.ax.plot([p0[0,0], p_base[0,0]], [p0[1,0], p_base[1,0]], [p0[2,0], p_base[2,0]], 'k-o', linewidth=3)
        self.ax.plot([p_base[0,0], p_hombro[0,0]], [p_base[1,0], p_hombro[1,0]], [p_base[2,0], p_hombro[2,0]], 'r-o', linewidth=3)
        self.ax.plot([p_hombro[0,0], p_codo[0,0]], [p_hombro[1,0], p_codo[1,0]], [p_hombro[2,0], p_codo[2,0]], 'b-o', linewidth=3)
        self.ax.plot([p_codo[0,0], p_muneca[0,0]], [p_codo[1,0], p_muneca[1,0]], [p_codo[2,0], p_muneca[2,0]], 'g-o', linewidth=3) # Link L3
        self.ax.plot([p_muneca[0,0], p_punta[0,0]], [p_muneca[1,0], p_punta[1,0]], [p_muneca[2,0], p_punta[2,0]], 'c-o', linewidth=3) # Link L4
        self.ax.scatter(p_punta[0,0], p_punta[1,0], p_punta[2,0], color='k', s=40)
        
        # Ejes locales (quiver)
        self.ax.quiver(p_punta[0,0], p_punta[1,0], p_punta[2,0], H_efector[0,0], H_efector[1,0], H_efector[2,0], color='r', length=3) # X
        self.ax.quiver(p_punta[0,0], p_punta[1,0], p_punta[2,0], H_efector[0,1], H_efector[1,1], H_efector[2,1], color='g', length=3) # Y
        self.ax.quiver(p_punta[0,0], p_punta[1,0], p_punta[2,0], H_efector[0,2], H_efector[1,2], H_efector[2,2], color='b', length=3) # Z
        
        # Obtenemos los ángulos en grados para el título
        t1_deg = np.rad2deg(t1)
        t2_deg = np.rad2deg(t2)
        t3_deg = np.rad2deg(t3)
        self.ax.set_title(f"Cint={t1_deg:.0f} Hom={t2_deg:.0f} Codo={t3_deg:.0f}")