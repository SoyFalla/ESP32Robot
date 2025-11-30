import tkinter as tk
from tkinter import ttk, messagebox
import serial
import serial.tools.list_ports
import threading
import time
import numpy as np
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure
from mpl_toolkits.mplot3d import Axes3D

# ==========================
# Variables globales y Constantes
# ==========================
esp = None
puerto_conectado = None
stop_thread = False
angulo_actual = 90.0; angulo_actual_2 = 90.0; angulo_actual_3 = 90.0; angulo_actual_4 = 90.0; angulo_actual_5 = 90.0
movimiento_activo = False
posicion_final = [0.0, 0.0, 0.0]; orientacion = [0.0, 0.0, 0.0]
L1 = 10.01; L2 = 10.0; L3 = 5.7; L4 = 12.92


primera_lectura_recibida = False
serial_log_queue = []
log_listbox = None

# --- MODIFICADO: Ahora 'LIN' es una opción ---
control_mode = 'FK' 
graph_mode = 'Write' 

log_all_serial = False 

# ==========================
# Funciones matemáticas (Sin cambios)
# ==========================
def deg2rad(a): return np.deg2rad(a)
def Rz(a): return np.array([[np.cos(a), -np.sin(a), 0, 0],[np.sin(a),  np.cos(a), 0, 0],[0, 0, 1, 0],[0, 0, 0, 1]])
def Ry(a): return np.array([[np.cos(a), 0, np.sin(a), 0],[0, 1, 0, 0],[-np.sin(a), 0, np.cos(a), 0],[0, 0, 0, 1]])
def Rx(a): return np.array([[1, 0, 0, 0],[0, np.cos(a), -np.sin(a), 0],[0, np.sin(a),  np.cos(a), 0],[0, 0, 0, 1]])
def Tz(d): return np.array([[1, 0, 0, 0],[0, 1, 0, 0],[0, 0, 1, d],[0, 0, 0, 1]])
def Tx(d): return np.array([[1, 0, 0, d],[0, 1, 0, 0],[0, 0, 1, 0],[0, 0, 0, 1]])

# ==========================
# Cinemática y dibujo (Sin cambios)
# ==========================
def dibujar_robot(angulos_rad): 
    try:
        elev = ax.elev; azim = ax.azim
    except AttributeError:
        elev = 25; azim = 45
    home_rad = np.pi / 2.0
    t1, t2, t3, t4, t5 = [a - home_rad for a in angulos_rad]
    t4 = t4 + np.pi / 4.0 # Offset de 45 grados para servo 4

    H_base = Rz(t1) @ Tz(L1)
    H_hombro = H_base @ Ry(t2) @ Tz(L2)
    H_codo = H_hombro @ Ry(t3) @ Tz(L3)
    H_muneca = H_codo @ Ry(t4)
    
    # --- Corrección de Cinemática (ya estaba bien) ---
    H_punta_link = H_muneca @ Tz(L4)
    H_efector = H_punta_link @ Rx(t5) # Corrección: t5 es rotación en X local (Roll)

    p0 = np.array([[0], [0], [0], [1]])
    p_base = H_base @ p0; p_hombro = H_hombro @ p0; p_codo = H_codo @ p0
    p_muneca = H_muneca @ p0
    p_punta = H_punta_link @ p0 
    
    ax.cla() 
    ax.set_xlim(-25, 25); ax.set_ylim(-25, 25); ax.set_zlim(0, 40) 
    ax.set_xlabel('X (Adelante)'); ax.set_ylabel('Y (Lado)'); ax.set_zlabel('Z (Arriba)')
    ax.grid(True); ax.view_init(elev=elev, azim=azim)
    
    ax.plot([p0[0,0], p_base[0,0]], [p0[1,0], p_base[1,0]], [p0[2,0], p_base[2,0]], 'k-o', linewidth=3)
    ax.plot([p_base[0,0], p_hombro[0,0]], [p_base[1,0], p_hombro[1,0]], [p_base[2,0], p_hombro[2,0]], 'r-o', linewidth=3)
    ax.plot([p_hombro[0,0], p_codo[0,0]], [p_hombro[1,0], p_codo[1,0]], [p_hombro[2,0], p_codo[2,0]], 'b-o', linewidth=3)
    ax.plot([p_codo[0,0], p_muneca[0,0]], [p_codo[1,0], p_muneca[1,0]], [p_codo[2,0], p_muneca[2,0]], 'g-o', linewidth=3)
    ax.plot([p_muneca[0,0], p_punta[0,0]], [p_muneca[1,0], p_punta[1,0]], [p_muneca[2,0], p_punta[2,0]], 'c-o', linewidth=3)
    ax.scatter(p_punta[0,0], p_punta[1,0], p_punta[2,0], color='k', s=40)
    
    # Ejes locales (quiver)
    ax.quiver(p_punta[0,0], p_punta[1,0], p_punta[2,0], H_efector[0,0], H_efector[1,0], H_efector[2,0], color='r', length=3)
    ax.quiver(p_punta[0,0], p_punta[1,0], p_punta[2,0], H_efector[0,1], H_efector[1,1], H_efector[2,1], color='g', length=3)
    ax.quiver(p_punta[0,0], p_punta[1,0], p_punta[2,0], H_efector[0,2], H_efector[1,2], H_efector[2,2], color='b', length=3)
    
    ax.set_title(f"Cint={np.rad2deg(t1):.0f} Hom={np.rad2deg(t2):.0f} Codo={np.rad2deg(t3):.0f}")
    canvas.draw()

# ==========================
# Serial (Funciones de conexión y lectura)
# ==========================
def listar_puertos():
    ports = serial.tools.list_ports.comports()
    lista = [p.device for p in ports]
    combo_puertos['values'] = lista
    if lista: combo_puertos.current(0)
    else: combo_puertos.set("No hay puertos")

def conectar_serial():
    global esp, puerto_conectado, stop_thread, primera_lectura_recibida, serial_log_queue, log_all_serial
    
    if esp and esp.is_open:
        stop_thread = True; esp.close(); esp = None
        btn_conectar.config(text="Conectar", bg="lightgreen")
        lbl_estado.config(text="Estado: DESCONECTADO", fg="red")
        serial_log_queue.clear() 
        if log_listbox:
            log_listbox.delete(0, tk.END) 
        
        # --- MODIFICADO: Resetear el nuevo Combobox y modos ---
        if combo_control_mode:
            combo_control_mode.current(0) # Volver a 'Control Manual (FK)'
            on_control_mode_change(None) # Actualizar UI al estado FK
        if graph_mode == 'Read':
            toggle_graph_mode()
        if log_all_serial:
            toggle_log_mode() 
        return
        
    puerto = combo_puertos.get()
    if not puerto or "No hay" in puerto:
        messagebox.showwarning("Advertencia", "No hay ningún puerto disponible.")
        return
    try:
        esp = serial.Serial(puerto, 115200, timeout=1)
        puerto_conectado = puerto; stop_thread = False
        primera_lectura_recibida = False 
        
        lbl_estado.config(text=f"Conectado a {puerto}", fg="green")
        btn_conectar.config(text="Desconectar", bg="salmon")
        threading.Thread(target=leer_serial, daemon=True).start()
        
        # --- MODIFICADO: Poner en modo IK al conectar ---
        if combo_control_mode:
            combo_control_mode.current(1) # Poner en 'Cinemática Inversa (IK)'
            on_control_mode_change(None) # Actualizar UI
            
        if graph_mode == 'Write':
            toggle_graph_mode()  
            
    except Exception as e:
        messagebox.showerror("Error", f"No se pudo conectar: {e}")

def leer_serial():
    global angulo_actual, angulo_actual_2, angulo_actual_3, angulo_actual_4, angulo_actual_5
    global posicion_final, orientacion, movimiento_activo, stop_thread, primera_lectura_recibida
    global serial_log_queue, log_all_serial 
    
    while not stop_thread:
        try:
            if esp and esp.is_open:
                linea = esp.readline().decode().strip()
                if linea:
                    
                    if "A1:" in linea and "X:" in linea:
                        partes = linea.split(",")
                        datos = {}
                        for p in partes:
                            kv = p.split(":")
                            if len(kv) == 2: datos[kv[0]] = float(kv[1]) 
                        angulo_actual   = datos.get("A1", angulo_actual)
                        angulo_actual_2 = datos.get("A2", angulo_actual_2)
                        angulo_actual_3 = datos.get("A3", angulo_actual_3)
                        angulo_actual_4 = datos.get("A4", angulo_actual_4)
                        angulo_actual_5 = datos.get("A5", angulo_actual_5)
                        posicion_final = [datos.get("X", 0), datos.get("Y", 0), datos.get("Z", 0)]
                        orientacion = [datos.get("Rx", 0), datos.get("Ry", 0), datos.get("Rz", 0)]
                        movimiento_activo = False
                        if not primera_lectura_recibida:
                            primera_lectura_recibida = True
                        
                        if log_all_serial:
                            serial_log_queue.append(linea)
                            
                    else:
                        serial_log_queue.append(linea) 
                        
        except Exception as e: 
            serial_log_queue.append(f"Error de lectura: {e}")
        time.sleep(0.05) 

# ==========================
# Funciones de Control
# ==========================

# --- MODIFICADO: Reemplaza a toggle_control_mode() ---
def on_control_mode_change(event):
    global control_mode
    
    selected_mode = combo_control_mode.get()
    
    # Deshabilitar todos los widgets de control primero
    for w in fk_widgets: w.config(state='disabled')
    for w in ik_lin_fields_widgets: w.config(state='disabled')
    for w in lin_only_widgets: w.config(state='disabled')
    
    # Ocultar todos los botones de envío
    btn_enviar_angulos.grid_remove()
    btn_enviar_ik_muñeca.grid_remove()
    btn_enviar_ik_lineal.grid_remove()

    if selected_mode == "Control Manual (FK)":
        control_mode = 'FK'
        for w in fk_widgets: w.config(state='normal')
        btn_enviar_angulos.grid(row=9, column=0, columnspan=3, pady=5) # Mostrar botón FK
        
    elif selected_mode == "Cinemática Inversa (IK)":
        control_mode = 'IK'
        for w in ik_lin_fields_widgets: w.config(state='normal')
        btn_enviar_ik_muñeca.grid(row=19, column=0, columnspan=3, pady=(10,5)) # Mostrar botón IK
        
    elif selected_mode == "Movimiento Lineal (L)":
        control_mode = 'LIN'
        for w in ik_lin_fields_widgets: w.config(state='normal')
        for w in lin_only_widgets: w.config(state='normal')
        btn_enviar_ik_lineal.grid(row=19, column=0, columnspan=3, pady=(10,5)) # Mostrar botón Lineal
# --------------------------------------------------

def toggle_graph_mode():
    global graph_mode
    if graph_mode == 'Write':
        graph_mode = 'Read'
        btn_toggle_graph_mode.config(text="Gráfico: Leyendo (Telemetría)", bg="lightyellow")
    else:
        graph_mode = 'Write'
        btn_toggle_graph_mode.config(text="Gráfico: Escribiendo (Sliders)", bg="lightcyan")

def toggle_log_mode():
    global log_all_serial
    if log_all_serial:
        log_all_serial = False
        btn_toggle_log_mode.config(text="Log: Debug Only", bg="lightgray")
    else:
        log_all_serial = True
        btn_toggle_log_mode.config(text="Log: All", bg="lightgreen")

def on_slider_move(valor_flotante, indice):
    if control_mode == 'FK':
        var_angulos[indice].set(round(float(valor_flotante), 2))

def enviar_angulo():
    global movimiento_activo
    if not esp or not esp.is_open:
        lbl_estado.config(text="No conectado", fg="red")
        return
    try:
        angulos = [var.get() for var in var_angulos]
        mensaje = "A," + ",".join([f"{angulo:.2f}" for angulo in angulos]) + "\n"
        esp.write(mensaje.encode())
        movimiento_activo = True
        lbl_estado.config(text="Estado: MOVIÉNDOSE (FK)", fg="orange")
        lbl_enviado.config(text=f"Ángulos (A) enviados: {', '.join([f'{angulo:.2f}°' for angulo in angulos])}")
    except Exception as e:
        lbl_estado.config(text=f"Error: {e}", fg="red")

def enviar_comando_ik_muñeca():
    global movimiento_activo
    if not esp or not esp.is_open: return
    try:
        Px = var_ik_x.get(); Py = var_ik_y.get(); Pz = var_ik_z.get()
        orientacion_str = combo_orientacion.get()
        V_vec = {"Adelante (+X)": (1,0,0), "Atrás (-X)": (-1,0,0),
                 "Arriba (+Z)": (0,0,1), "Abajo (-Z)": (0,0,-1),
                 "Derecha (+Y)": (0,1,0), "Izquierda (-Y)": (0,-1,0)}
        (Vx, Vy, Vz) = V_vec.get(orientacion_str, (0,0,1)) # Default Arriba
        align_str = combo_alinear.get()
        AlignAxis = 1.0 if align_str == "Alinear a Eje Y" else 0.0
        Desfase = var_ik_desfase.get()
        
        # Comando "G" (8 parámetros)
        mensaje = f"G,{Px:.2f},{Py:.2f},{Pz:.2f},{Vx:.1f},{Vy:.1f},{Vz:.1f},{AlignAxis:.1f},{Desfase:.1f}\n"
        esp.write(mensaje.encode())
        movimiento_activo = True
        lbl_estado.config(text="Estado: CALCULANDO IK (G)", fg="orange")
        lbl_enviado.config(text=f"IK (G) enviado: P_wrist / V / Align")
    except Exception as e:
        lbl_estado.config(text=f"Error: {e}", fg="red")

# --- NUEVA FUNCIÓN PARA ENVIAR COMANDO LINEAL "L" ---
def enviar_comando_ik_lineal():
    global movimiento_activo
    if not esp or not esp.is_open: return
    try:
        # Lee los mismos parámetros que IK
        Px = var_ik_x.get(); Py = var_ik_y.get(); Pz = var_ik_z.get()
        orientacion_str = combo_orientacion.get()
        V_vec = {"Adelante (+X)": (1,0,0), "Atrás (-X)": (-1,0,0),
                 "Arriba (+Z)": (0,0,1), "Abajo (-Z)": (0,0,-1),
                 "Derecha (+Y)": (0,1,0), "Izquierda (-Y)": (0,-1,0)}
        (Vx, Vy, Vz) = V_vec.get(orientacion_str, (0,0,1)) # Default Arriba
        align_str = combo_alinear.get()
        AlignAxis = 1.0 if align_str == "Alinear a Eje Y" else 0.0
        Desfase = var_ik_desfase.get()
        
        # --- Lee el nuevo parámetro de Duración ---
        Duracion = var_ik_duracion.get()
        if Duracion < 0.1: Duracion = 0.1 # Evitar duración cero
        
        # Comando "L" (9 parámetros)
        mensaje = f"L,{Px:.2f},{Py:.2f},{Pz:.2f},{Vx:.1f},{Vy:.1f},{Vz:.1f},{AlignAxis:.1f},{Desfase:.1f},{Duracion:.2f}\n"
        esp.write(mensaje.encode())
        movimiento_activo = True
        lbl_estado.config(text="Estado: MOVIENDO LINEAL (L)", fg="orange")
        lbl_enviado.config(text=f"Lineal (L) enviado: P / V / Align / Dur")
    except Exception as e:
        lbl_estado.config(text=f"Error: {e}", fg="red")
# --------------------------------------------------

def on_entry_change(event, index): 
    if control_mode == 'FK':
        try:
            nuevo_valor = var_angulos[index].get()
            if 0 <= nuevo_valor <= 180: sliders_list[index].set(nuevo_valor)
            else:
                messagebox.showwarning("Valor Inválido", "El ángulo debe estar entre 0 y 180 grados.")
                var_angulos[index].set(round(sliders_list[index].get(), 2))
        except ValueError:
            messagebox.showerror("Error de Entrada", "Por favor, introduce un número válido.")
            var_angulos[index].set(round(sliders_list[index].get(), 2))
        
# ==========================
# Actualizar UI y gráfico
# ==========================
def actualizar_ui():
    global serial_log_queue, log_listbox
    
    # 1. Actualizar etiquetas de telemetría (siempre)
    lbl_ang_actual.config(text=f"Ángulos (A1-A5): {angulo_actual:.1f}, {angulo_actual_2:.1f}, {angulo_actual_3:.1f}, {angulo_actual_4:.1f}, {angulo_actual_5:.1f}")
    lbl_pos.config(text=f"Posición (X,Y,Z): [{posicion_final[0]:.2f}, {posicion_final[1]:.2f}, {posicion_final[2]:.2f}]")
    lbl_ori.config(text=f"Orientación (Rx,Ry,Rz): [{orientacion[0]:.2f}, {orientacion[1]:.2f}, {orientacion[2]:.2f}]")
    lbl_estado.config(
        text="Estado: MOVIÉNDOSE" if movimiento_activo else (f"Conectado a {puerto_conectado}" if esp and esp.is_open else "Estado: DESCONECTADO"),
        fg="orange" if movimiento_activo else ("green" if esp and esp.is_open else "red")
    )
    
    # 2. Procesar la cola de logs (sin cambios)
    if log_listbox: 
        while serial_log_queue: 
            try:
                mensaje = serial_log_queue.pop(0)
                log_listbox.insert(tk.END, mensaje)
                log_listbox.yview(tk.END) 
                if log_listbox.size() > 100:
                    log_listbox.delete(0)
            except Exception:
                pass 
    
    if (not primera_lectura_recibida and esp and esp.is_open):
        root.after(100, actualizar_ui)
        return
    
    angulos_rad_para_grafico = []
    
    # --- MODIFICADO: Lógica de Actualización de Controles ---
    if control_mode == 'IK' or control_mode == 'LIN':
        angulos_recibidos_deg = [angulo_actual, angulo_actual_2, angulo_actual_3, angulo_actual_4, angulo_actual_5]
        for i in range(5):
            var_angulos[i].set(angulos_recibidos_deg[i])
            sliders_list[i].set(angulos_recibidos_deg[i])

    # 5. Lógica de Visualización (sin cambios)
    if graph_mode == 'Read':
        angulos_recibidos_deg = [angulo_actual, angulo_actual_2, angulo_actual_3, angulo_actual_4, angulo_actual_5]
        angulos_rad_para_grafico = [deg2rad(a) for a in angulos_recibidos_deg]
    else: # graph_mode == 'Write'
        angulos_deg_sliders = [var.get() for var in var_angulos]
        angulos_rad_para_grafico = [deg2rad(a) for a in angulos_deg_sliders]
    
    # 6. Dibujar (sin cambios)
    if angulos_rad_para_grafico:
        dibujar_robot(angulos_rad_para_grafico) 
    
    root.after(100, actualizar_ui)

# ==========================
# UI con Grid y Frames
# ==========================
root = tk.Tk()
root.title("Control Robot 5-DOF (IK, FK y Lineal)")
root.geometry("1200x900") 

# --- Variables de Tkinter ---
var_angulos = [tk.DoubleVar(value=90.0) for _ in range(5)]
var_ik_x = tk.DoubleVar(value=L3+L4); var_ik_y = tk.DoubleVar(value=0.0); var_ik_z = tk.DoubleVar(value=L1+L2)
var_ik_desfase = tk.DoubleVar(value=0.0) 
# --- NUEVA VARIABLE ---
var_ik_duracion = tk.DoubleVar(value=2.0) # Duración en segundos para mov. lineal
# --------------------------------------------------

# Configurar la cuadrícula principal
root.grid_columnconfigure(0, weight=1); root.grid_columnconfigure(1, weight=3); root.grid_rowconfigure(0, weight=1)    

# --- FRAME IZQUIERDA (Columna 0) ---
frame_izquierda = tk.Frame(root, borderwidth=2, relief="groove")
frame_izquierda.grid(row=0, column=0, sticky="nsew", padx=5, pady=5)
frame_izquierda.grid_columnconfigure(0, weight=1, minsize=130); frame_izquierda.grid_columnconfigure(1, weight=3); frame_izquierda.grid_columnconfigure(2, weight=1)

# --- Fila 0: Comunicación (Sin cambios) ---
frame_comunicacion = tk.Frame(frame_izquierda); frame_comunicacion.grid(row=0, column=0, columnspan=3, pady=10, sticky="ew") 
lbl_comunicaciones = tk.Label(frame_comunicacion, text="Control de Conexión Serial", font=('Arial', 10, 'bold')); lbl_comunicaciones.pack(side=tk.TOP)
combo_puertos = ttk.Combobox(frame_comunicacion, state="readonly", width=15); combo_puertos.pack(side=tk.LEFT, padx=5)
btn_refresh = ttk.Button(frame_comunicacion, text="🔄", width=3, command=listar_puertos); btn_refresh.pack(side=tk.LEFT, padx=2)
btn_conectar = tk.Button(frame_comunicacion, text="Conectar", bg="lightgreen", command=conectar_serial); btn_conectar.pack(side=tk.LEFT, padx=5)
# --- Fila 1: Separador (Sin cambios) ---
ttk.Separator(frame_izquierda, orient='horizontal').grid(row=1, column=0, columnspan=3, sticky='ew', pady=10)
# --- Fila 2-9: Control por Ángulos (FK) (Sin cambios) ---
lbl_fk_titulo = tk.Label(frame_izquierda, text="Control por Ángulos (FK)", font=('Arial', 10, 'bold')); lbl_fk_titulo.grid(row=2, column=0, columnspan=3, pady=5)
lbl_sliders = tk.Label(frame_izquierda, text="Sliders"); lbl_sliders.grid(row=3, column=1)
lbl_manual = tk.Label(frame_izquierda, text="Manual (Grados)"); lbl_manual.grid(row=3, column=2)
nombres_angulos = ["Cintura (A1):", "Hombro (A2):", "Codo (A3):", "Muñeca (A4):", "Herramienta (A5):"]
sliders_list = []; entries_list = []
for i in range(5):
    lbl_ang = tk.Label(frame_izquierda, text=nombres_angulos[i]); lbl_ang.grid(row=4 + i, column=0, padx=10, pady=5, sticky="w")
    slider = ttk.Scale(frame_izquierda, from_=0, to=180, orient="horizontal", command=lambda val, idx=i: on_slider_move(val, idx), value=90)
    slider.grid(row=4 + i, column=1, padx=5, pady=5, sticky="ew"); sliders_list.append(slider)
    entry = ttk.Entry(frame_izquierda, width=8, textvariable=var_angulos[i]); entry.bind('<Return>', lambda event, idx=i: on_entry_change(event, idx)) 
    entry.grid(row=4 + i, column=2, padx=10, pady=5, sticky="w"); entries_list.append(entry)
btn_enviar_angulos = tk.Button(frame_izquierda, text="Mover a estos Ángulos (A)", bg="lightblue", command=enviar_angulo)
btn_enviar_angulos.grid(row=9, column=0, columnspan=3, pady=5)
# --- Fila 10: Separador ---
ttk.Separator(frame_izquierda, orient='horizontal').grid(row=10, column=0, columnspan=3, sticky='ew', pady=10)
# --- Fila 11-19: Cinemática Inversa (IK) ---
lbl_ik_titulo = tk.Label(frame_izquierda, text="Cinemática Inversa y Lineal", font=('Arial', 10, 'bold'))
lbl_ik_titulo.grid(row=11, column=0, columnspan=3, pady=5)
tk.Label(frame_izquierda, text="Pos X (Adelante):").grid(row=12, column=0, sticky='w', padx=10, pady=2)
entry_x = ttk.Entry(frame_izquierda, width=10, textvariable=var_ik_x); entry_x.grid(row=12, column=1, columnspan=2, sticky='w', padx=5)
tk.Label(frame_izquierda, text="Pos Y (Lado):").grid(row=13, column=0, sticky='w', padx=10, pady=2)
entry_y = ttk.Entry(frame_izquierda, width=10, textvariable=var_ik_y); entry_y.grid(row=13, column=1, columnspan=2, sticky='w', padx=5)
tk.Label(frame_izquierda, text="Pos Z (Arriba):").grid(row=14, column=0, sticky='w', padx=10, pady=2)
entry_z = ttk.Entry(frame_izquierda, width=10, textvariable=var_ik_z); entry_z.grid(row=14, column=1, columnspan=2, sticky='w', padx=5)
tk.Label(frame_izquierda, text="Apuntar Herramienta:").grid(row=15, column=0, sticky='w', padx=10, pady=2)
orientaciones_list = ["Adelante (+X)", "Atrás (-X)", "Arriba (+Z)", "Abajo (-Z)", "Derecha (+Y)", "Izquierda (-Y)"]
combo_orientacion = ttk.Combobox(frame_izquierda, values=orientaciones_list, state="readonly", width=15)
combo_orientacion.grid(row=15, column=1, columnspan=2, padx=5, pady=5, sticky="w"); combo_orientacion.current(2) # Default Arriba
tk.Label(frame_izquierda, text="Alinear Giro a:").grid(row=16, column=0, sticky='w', padx=10, pady=2)
alinear_list = ["Alinear a Eje X", "Alinear a Eje Y"]
combo_alinear = ttk.Combobox(frame_izquierda, values=alinear_list, state="readonly", width=15)
combo_alinear.grid(row=16, column=1, columnspan=2, padx=5, pady=5, sticky="w"); combo_alinear.current(0)
tk.Label(frame_izquierda, text="Desfase Giro (°):").grid(row=17, column=0, sticky='w', padx=10, pady=2)
entry_desfase = ttk.Entry(frame_izquierda, width=10, textvariable=var_ik_desfase)
entry_desfase.grid(row=17, column=1, columnspan=2, sticky='w', padx=5)

# --- NUEVO: Campo de Duración (Fila 18) ---
tk.Label(frame_izquierda, text="Duración (s) [Lineal]:").grid(row=18, column=0, sticky='w', padx=10, pady=2)
entry_duracion = ttk.Entry(frame_izquierda, width=10, textvariable=var_ik_duracion)
entry_duracion.grid(row=18, column=1, columnspan=2, sticky='w', padx=5)
# ---------------------------------------------

# --- MODIFICADO: Botones (Fila 19) ---
# (Se añaden al grid dinámicamente)
btn_enviar_ik_muñeca = tk.Button(frame_izquierda, text="Mover a Pose (IK)", bg="lightgreen", command=enviar_comando_ik_muñeca)
btn_enviar_ik_lineal = tk.Button(frame_izquierda, text="Mover a Pose (Lineal)", bg="lightcoral", command=enviar_comando_ik_lineal)
# ---------------------------------------------

tk.Label(frame_izquierda, text="").grid(row=20, column=0) # Espaciador
# --- Fila 21-23: Controles Globales y Estado ---
ttk.Separator(frame_izquierda, orient='horizontal').grid(row=21, column=0, columnspan=3, sticky='ew', pady=10)

# --- MODIFICADO: Reemplazo del botón por un Combobox ---
tk.Label(frame_izquierda, text="Modo de Control:", font=('Arial', 10, 'bold')).grid(row=22, column=0, sticky='w', padx=10)
control_modes_list = ["Control Manual (FK)", "Cinemática Inversa (IK)", "Movimiento Lineal (L)"]
combo_control_mode = ttk.Combobox(frame_izquierda, values=control_modes_list, state="readonly", width=25)
combo_control_mode.grid(row=22, column=1, columnspan=2, padx=5, pady=5, sticky="w")
combo_control_mode.current(0)
combo_control_mode.bind("<<ComboboxSelected>>", on_control_mode_change)
# -----------------------------------------------------

btn_toggle_graph_mode = tk.Button(frame_izquierda, text="Gráfico: Escribiendo (Sliders)", bg="lightcyan", command=toggle_graph_mode)
btn_toggle_graph_mode.grid(row=23, column=0, columnspan=3, pady=5, sticky='ew')
lbl_enviado = tk.Label(frame_izquierda, text="Ángulos enviados: ---")
lbl_enviado.grid(row=24, column=0, columnspan=3, pady=5) 

# --- MODIFICADO: Listas de Widgets para habilitar/deshabilitar ---
fk_widgets = sliders_list + entries_list 
ik_lin_fields_widgets = [entry_x, entry_y, entry_z, 
                         combo_orientacion, 
                         combo_alinear, 
                         entry_desfase]
lin_only_widgets = [entry_duracion]
# ----------------------------------------------------------------

# --- FRAME DERECHA (Columna 1) (Sin cambios) ---
frame_derecha = tk.Frame(root, borderwidth=2, relief="groove")
frame_derecha.grid(row=0, column=1, sticky="nsew", padx=5, pady=5)
frame_derecha.grid_columnconfigure(0, weight=1); frame_derecha.grid_rowconfigure(0, weight=3); frame_derecha.grid_rowconfigure(1, weight=0); frame_derecha.grid_rowconfigure(2, weight=1)    
frame_estado = tk.Frame(frame_derecha); frame_estado.grid(row=0, column=0, sticky="new", pady=5); frame_estado.grid_columnconfigure(0, weight=1) 
lbl_estado_titulo = tk.Label(frame_estado, text="Estado de la Conexión", font=('Arial', 10, 'bold')); lbl_estado_titulo.pack(side=tk.TOP, pady=5)
lbl_estado = tk.Label(frame_derecha, text="Estado: DESCONECTADO", fg="red"); lbl_estado.grid(row=0, column=0, sticky="n", pady=40) 
fig = Figure(figsize=(5, 4), dpi=100); ax = fig.add_subplot(111, projection='3d') 
canvas = FigureCanvasTkAgg(fig, master=frame_derecha); canvas_widget = canvas.get_tk_widget()
canvas_widget.grid(row=0, column=0, sticky="nsew", padx=5, pady=(70, 5)) 
frame_detalles = tk.Frame(frame_derecha); frame_detalles.grid(row=1, column=0, sticky="sew", padx=5, pady=5); frame_detalles.grid_columnconfigure(0, weight=1) 
lbl_detalles_titulo = tk.Label(frame_detalles, text="Datos de Telemetría (Recibidos del ESP32)", font=('Arial', 10, 'bold')); lbl_detalles_titulo.pack(pady=5)
lbl_ang_actual = tk.Label(frame_detalles, text="Ángulos (A1-A5): ---"); lbl_ang_actual.pack()
lbl_pos = tk.Label(frame_detalles, text="Posición (X,Y,Z): ---"); lbl_pos.pack()
lbl_ori = tk.Label(frame_detalles, text="Orientación (Rx,Ry,Rz): ---"); lbl_ori.pack()
frame_serial_log = tk.Frame(frame_derecha); frame_serial_log.grid(row=2, column=0, sticky="nsew", padx=5, pady=(10,5))
frame_serial_log.grid_columnconfigure(0, weight=1); frame_serial_log.grid_columnconfigure(1, weight=0); frame_serial_log.grid_rowconfigure(1, weight=1) 
lbl_log_titulo = tk.Label(frame_serial_log, text="Monitor Serial (Debug ESP32)", font=('Arial', 10, 'bold')); lbl_log_titulo.grid(row=0, column=0, pady=(5,2), sticky="w") 
btn_toggle_log_mode = tk.Button(frame_serial_log, text="Log: Debug Only", bg="lightgray", command=toggle_log_mode, height=1); btn_toggle_log_mode.grid(row=0, column=1, pady=(5,2), padx=5, sticky="e") 
log_frame_interno = tk.Frame(frame_serial_log); log_frame_interno.grid(row=1, column=0, columnspan=2, sticky="nsew", padx=5); log_frame_interno.grid_columnconfigure(0, weight=1); log_frame_interno.grid_rowconfigure(0, weight=1)
log_scrollbar = ttk.Scrollbar(log_frame_interno, orient="vertical"); log_scrollbar.grid(row=0, column=1, sticky="ns")
log_listbox = tk.Listbox(log_frame_interno, height=6, yscrollcommand=log_scrollbar.set, font=("Courier New", 9)); log_listbox.grid(row=0, column=0, sticky="nsew")
log_scrollbar.config(command=log_listbox.yview)
# --------------------------------------------------


# --- Manejo del cierre de la ventana (Sin cambios) ---
def on_closing():
    global stop_thread
    stop_thread = True
    if esp and esp.is_open: esp.close()
    root.destroy()
root.protocol("WM_DELETE_WINDOW", on_closing)

# --- Inicializar ---
listar_puertos()
actualizar_ui() 
# --- MODIFICADO: Llamar a la nueva función al inicio ---
on_control_mode_change(None) 
toggle_graph_mode() 
root.mainloop()