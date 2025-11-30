# app.py
import tkinter as tk
from tkinter import ttk, messagebox, filedialog
import queue # Para la cola de logs
import time

# Importamos nuestras clases personalizadas
from serial_manager import SerialManager
from robot_visualizer import RobotVisualizer

# Importamos las bibliotecas de gráficos
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure

class RobotApp:
    """
    Clase principal que encapsula toda la lógica de la aplicación,
    la UI y el estado.
    """
    
    def __init__(self, root):
        self.root = root
        self.root.title("Control Robot 5-DOF (IK, FK y Lineal)")
        self.root.geometry("1400x900") # Ventana ancha para 3 columnas

        # --- RE-INTRODUCIDAS VARIABLES DE MODO EN VIVO ---
        self.last_slider_send_time = 0
        self.SLIDER_SEND_INTERVAL = 0.05 # 50ms (20 envíos/seg máx)

        # --- 1. Estado de la Aplicación ---
        self.current_angles = [90.0] * 5
        self.position_final = [0.0] * 3
        self.orientation = [0.0] * 3
        self.control_mode = 'FK'
        self.graph_mode = 'Write'
        self.movimiento_activo = False
        self.log_all_serial = False
        self.serial_log_queue = queue.Queue()
        self.primera_lectura_recibida = False # Usado para la sincronización inicial
        self.is_playing = False
        
        # --- NUEVOS FLAGS PARA SINCRONIZACIÓN Y MODO EN VIVO ---
        self.sincronizacion_inicial_realizada = False
        self.fk_live_mode_enabled = False # Deshabilitado por defecto


        # --- 2. Componentes ---
        self.serial = SerialManager(self.on_serial_data, self.on_serial_log)
        self.visualizer = None
        self.canvas = None

        # --- 3. Variables de Tkinter ---
        self.var_angulos = [tk.DoubleVar(value=90.0) for _ in range(5)]
        self.var_ik_x = tk.DoubleVar(value=5.7 + 12.92) # L3+L4
        self.var_ik_y = tk.DoubleVar(value=0.0)
        self.var_ik_z = tk.DoubleVar(value=10.01 + 10.0) # L1+L2
        self.var_ik_desfase = tk.DoubleVar(value=0.0)
        self.var_ik_duracion = tk.DoubleVar(value=2.0)
        
        # Variables para programa
        self.var_wait_duration = tk.DoubleVar(value=1.0) 
        self.var_do_pin = tk.IntVar(value=2) # GPIO 2 (LED azul en muchos ESP32)
        self.var_do_state = tk.StringVar(value="ON")
        self.program_command_list = [] # Copia local de los comandos del programa
        self.var_program_debug = tk.StringVar(value="Selecciona un paso para ver detalles")


        # --- 4. Listas de Widgets ---
        self.sliders_list = []
        self.entries_list = []
        self.fk_widgets = []
        self.ik_lin_fields_widgets = []
        self.lin_only_widgets = []

        # --- 5. Construir la UI ---
        self.create_ui()

        # --- 6. Configurar cierre de ventana ---
        self.root.protocol("WM_DELETE_WINDOW", self.on_closing)
        
        # --- 7. Inicializar estado de la UI ---
        self.listar_puertos()
        self.on_control_mode_change(None)
        self.toggle_graph_mode() # Se pone en modo 'Read' (Telemetría) por defecto

    def run(self):
        """Inicia el bucle de actualización y el mainloop de Tkinter."""
        self.actualizar_ui_loop()
        self.root.mainloop()

    # ==========================
    # Callbacks del SerialManager
    # ==========================
    
    def on_serial_data(self, linea):
        """Callback para cuando SerialManager recibe datos de telemetría."""
        try:
            partes = linea.split(",")
            datos = {}
            for p in partes:
                kv = p.split(":")
                if len(kv) == 2: datos[kv[0]] = float(kv[1]) 
            
            self.current_angles = [
                datos.get("A1", self.current_angles[0]),
                datos.get("A2", self.current_angles[1]),
                datos.get("A3", self.current_angles[2]),
                datos.get("A4", self.current_angles[3]),
                datos.get("A5", self.current_angles[4]),
            ]
            self.position_final = [datos.get("X", 0), datos.get("Y", 0), datos.get("Z", 0)]
            self.orientation = [datos.get("Rx", 0), datos.get("Ry", 0), datos.get("Rz", 0)]
            self.movimiento_activo = False
            
            # Solo actualiza la bandera. El bucle de UI se encarga del resto.
            if not self.primera_lectura_recibida:
                self.primera_lectura_recibida = True
            
            if self.log_all_serial:
                self.serial_log_queue.put(linea)
                
        except Exception as e:
            self.serial_log_queue.put(f"Error parseando datos: {e}")

    def on_serial_log(self, linea):
        """Callback para cuando SerialManager recibe un log."""
        self.serial_log_queue.put(linea)

    # ==========================
    # Lógica de UI y Actualización
    # ==========================

    def _sync_fk_controls_to_robot(self):
        """
        (MODIFICADO) Actualiza los sliders y entries de FK con la telemetría actual,
        deshabilita el modo 'en vivo' y programa su reactivación en 1 segundo.
        """
        if not self.primera_lectura_recibida:
            return # No hay datos con qué sincronizar
        
        # 1. Deshabilitar 'en vivo' temporalmente
        self.fk_live_mode_enabled = False
            
        try:
            # 2. Sincronizar UI
            for i in range(5):
                angle = self.current_angles[i]
                self.var_angulos[i].set(angle)
                self.sliders_list[i].set(angle)
            self.on_serial_log("Controles FK sincronizados con el robot.")
            self.on_serial_log("Modo 'en vivo' se activará en 1 segundo...")

            # 3. Programar reactivación de modo 'en vivo'
            self.root.after(1000, self._enable_fk_live_mode)
            
        except Exception as e:
            self.on_serial_log(f"Error en _sync_fk_controls: {e}")

    def _enable_fk_live_mode(self):
        """(NUEVO) Habilita el modo 'en vivo' de FK."""
        # Solo se activa si seguimos en modo FK
        if self.control_mode == 'FK':
            self.fk_live_mode_enabled = True
            self.on_serial_log("Modo 'en vivo' FK HABILITADO.")

    def actualizar_ui_loop(self):
        """El bucle principal de actualización de la UI."""
        
        # 1. Actualizar etiquetas de telemetría
        self.lbl_ang_actual.config(text=f"Ángulos (A1-A5): {self.current_angles[0]:.1f}, {self.current_angles[1]:.1f}, {self.current_angles[2]:.1f}, {self.current_angles[3]:.1f}, {self.current_angles[4]:.1f}")
        self.lbl_pos.config(text=f"Posición (X,Y,Z): [{self.position_final[0]:.2f}, {self.position_final[1]:.2f}, {self.position_final[2]:.2f}]")
        self.lbl_ori.config(text=f"Orientación (Rx,Ry,Rz): [{self.orientation[0]:.2f}, {self.orientation[1]:.2f}, {self.orientation[2]:.2f}]")
        
        estado_txt = "Estado: DESCONECTADO"
        estado_color = "red"
        if self.serial.is_open():
            estado_txt = f"Conectado a {self.serial.port}"
            estado_color = "green"
            if self.is_playing:
                estado_txt = "Estado: REPRODUCIENDO PROGRAMA"
                estado_color = "purple"
            elif self.movimiento_activo:
                estado_txt = "Estado: MOVIÉNDOSE"
                estado_color = "orange"
        self.lbl_estado.config(text=estado_txt, fg=estado_color)

        # 2. Procesar la cola de logs
        while not self.serial_log_queue.empty():
            try:
                mensaje = self.serial_log_queue.get_nowait()
                
                if "Reproducción de programa completada" in mensaje or "Programa detenido" in mensaje:
                    self.is_playing = False
                
                if "Buffer de programa limpiado" in mensaje:
                    self.program_listbox.delete(0, tk.END)
                    self.program_command_list.clear() # Limpiar también la lista local
                    self.var_program_debug.set("Programa limpiado.")

                self.log_listbox.insert(tk.END, mensaje)
                self.log_listbox.yview(tk.END)
                if self.log_listbox.size() > 100:
                    self.log_listbox.delete(0)
            except queue.Empty:
                break
            except Exception:
                pass 

        # Si no estamos conectados, no hacer nada más
        if not self.serial.is_open():
            self.root.after(100, self.actualizar_ui_loop)
            return

        # Si estamos conectados pero esperando la primera telemetría
        if not self.primera_lectura_recibida:
            self.lbl_estado.config(text=f"Conectado a {self.serial.port}, esperando telemetría...", fg="blue")
            self.root.after(100, self.actualizar_ui_loop)
            return

        # 3. Sincronización Inicial (Solo ocurre una vez por conexión)
        if not self.sincronizacion_inicial_realizada:
            self._sync_fk_controls_to_robot()
            self.sincronizacion_inicial_realizada = True

        # 4. Lógica de Actualización de Controles (Continua)
        # Si NO estamos en modo FK, los sliders deben reflejar la telemetría (modo monitor).
        # Si ESTAMOS en modo FK, los sliders son controlados por el usuario y NO se actualizan aquí.
        if self.control_mode != 'FK':
            for i in range(5):
                self.var_angulos[i].set(self.current_angles[i])
                self.sliders_list[i].set(self.current_angles[i])
        
        # 5. Lógica de Visualización
        angulos_para_grafico = []
        if self.graph_mode == 'Read':
            # En modo "Leer", el gráfico SIEMPRE muestra la telemetría real
            angulos_para_grafico = self.current_angles
        else: # graph_mode == 'Write'
            # En modo "Escribir", el gráfico muestra la posición deseada (sliders)
            angulos_para_grafico = [var.get() for var in self.var_angulos]
        
        # 6. Dibujar
        if self.visualizer:
            self.visualizer.dibujar_robot(angulos_para_grafico)
            self.canvas.draw()
            
        self._actualizar_estado_botones()
        
        self.root.after(100, self.actualizar_ui_loop)

    def _actualizar_estado_botones(self):
        """Habilita o deshabilita botones según el estado de reproducción."""
        if self.is_playing:
            estado_normal = 'disabled'
            estado_play = 'disabled'
            estado_stop = 'normal'
        else:
            estado_normal = 'normal'
            estado_play = 'normal'
            estado_stop = 'disabled'

        # Botones de control manual
        self.btn_enviar_ik_muñeca.config(state=estado_normal)
        self.btn_enviar_ik_lineal.config(state=estado_normal)
        self.combo_control_mode.config(state=estado_normal)
        
        # Botones de programa
        self.btn_play_program.config(state=estado_play)
        self.btn_stop_program.config(state=estado_stop)
        self.btn_record_step.config(state=estado_normal)
        self.btn_record_wait.config(state=estado_normal)
        self.btn_record_digital.config(state=estado_normal)
        self.btn_clear_program.config(state=estado_normal)
        self.btn_save_program.config(state=estado_normal)
        self.btn_import_program.config(state=estado_normal)
        self.btn_export_program.config(state=estado_normal)

        # Actualiza el botón FK por separado
        self._update_fk_button_state()


    # ==========================
    # Callbacks de Widgets
    # ==========================

    def listar_puertos(self):
        ports = self.serial.list_ports()
        self.combo_puertos['values'] = ports
        if ports:
            self.combo_puertos.current(0)
        else:
            self.combo_puertos.set("No hay puertos")

    def conectar_serial(self):
        if self.serial.is_open():
            self.serial.disconnect()
            self.btn_conectar.config(text="Conectar", bg="lightgreen")
            self.log_listbox.delete(0, tk.END)
            self.program_listbox.delete(0, tk.END)
            self.primera_lectura_recibida = False 
            
            # --- MODIFICADO: Resetear flags de sincronización y modo en vivo ---
            self.sincronizacion_inicial_realizada = False
            self.fk_live_mode_enabled = False
            
            # Limpiar estado local del programa
            self.program_command_list.clear()
            self.var_program_debug.set("Programa local limpiado.")
            
            # Resetear modos
            self.combo_control_mode.current(0)
            self.on_control_mode_change(None)
            if self.graph_mode == 'Read': self.toggle_graph_mode()
            if self.log_all_serial: self.toggle_log_mode()
            return
            
        puerto = self.combo_puertos.get()
        success, message = self.serial.connect(puerto)
        
        if success:
            self.lbl_estado.config(text=message, fg="green")
            self.btn_conectar.config(text="Desconectar", bg="salmon")
            
            # Poner en modo FK y Telemetría al conectar
            self.combo_control_mode.current(0) # -> FK
            self.on_control_mode_change(None)
            if self.graph_mode == 'Write':
                self.toggle_graph_mode() # -> Pone en Read (Telemetría)
        else:
            messagebox.showerror("Error", message)

    def on_control_mode_change(self, event):
        selected_mode = self.combo_control_mode.get()
        
        # --- MODIFICADO: Captura el nuevo modo y deshabilita 'en vivo' si salimos de FK ---
        new_mode = 'FK' # Default
        if "Manual (FK)" in selected_mode: new_mode = 'FK'
        elif "Inversa (IK)" in selected_mode: new_mode = 'IK'
        elif "Lineal (L)" in selected_mode: new_mode = 'L'
        
        if self.control_mode == 'FK' and new_mode != 'FK':
            self.fk_live_mode_enabled = False
            self.on_serial_log("Modo 'en vivo' FK DESHABILITADO.")

        self.control_mode = new_mode
        
        for w in self.fk_widgets: w.config(state='disabled')
        for w in self.ik_lin_fields_widgets: w.config(state='disabled')
        for w in self.lin_only_widgets: w.config(state='disabled')
        
        self.btn_enviar_angulos.grid_remove()
        self.btn_enviar_ik_muñeca.grid_remove()
        self.btn_enviar_ik_lineal.grid_remove()

        if self.control_mode == 'FK':
            for w in self.fk_widgets: w.config(state='normal')
            self.btn_enviar_angulos.grid(row=9, column=0, columnspan=3, pady=5)
            self._update_fk_button_state() # Esto lo pondrá 'disabled'
            
            # --- MODIFICADO: Sincronizar al entrar en modo FK (esto armará el timer de 1s) ---
            if self.serial.is_open() and self.primera_lectura_recibida:
                 self._sync_fk_controls_to_robot()
                 
        elif self.control_mode == 'IK':
            for w in self.ik_lin_fields_widgets: w.config(state='normal')
            self.btn_enviar_ik_muñeca.grid(row=19, column=0, columnspan=3, pady=(10,5))
        elif self.control_mode == 'L':
            for w in self.ik_lin_fields_widgets: w.config(state='normal')
            for w in self.lin_only_widgets: w.config(state='normal')
            self.btn_enviar_ik_lineal.grid(row=19, column=0, columnspan=3, pady=(10,5))

    def toggle_graph_mode(self):
        if self.graph_mode == 'Write':
            self.graph_mode = 'Read'
            self.btn_toggle_graph_mode.config(text="Gráfico: Leyendo (Telemetría)", bg="lightyellow")
        else:
            self.graph_mode = 'Write'
            self.btn_toggle_graph_mode.config(text="Gráfico: Escribiendo (Sliders)", bg="lightcyan")

        self._update_fk_button_state() 

    def toggle_log_mode(self):
        if self.log_all_serial:
            self.log_all_serial = False
            self.btn_toggle_log_mode.config(text="Log: Debug Only", bg="lightgray")
        else:
            self.log_all_serial = True
            self.btn_toggle_log_mode.config(text="Log: All", bg="lightgreen")

    def on_slider_move(self, valor_flotante, indice):
        # --- LÓGICA DE MODO EN VIVO (OPCIÓN B) ---
        
        # 1. Actualizar el cuadro de texto (Entry)
        if self.control_mode == 'FK':
            valor_redondeado = round(float(valor_flotante), 2)
            self.var_angulos[indice].set(valor_redondeado)

        # 2. Lógica de "Modo en Vivo" (Live Mode)
        if (self.control_mode == 'FK' and 
            self.fk_live_mode_enabled and 
            self.serial.is_open()):
            
            # 3. Throttling (para no saturar el ESP32)
            current_time = time.time()
            if (current_time - self.last_slider_send_time) > self.SLIDER_SEND_INTERVAL:
                self.last_slider_send_time = current_time
                
                # 4. Enviar TODOS los ángulos FK
                self.enviar_angulos_fk() 

    def on_entry_change(self, event, index):
        # Cambiar el texto solo debe actualizar el slider si estamos en modo FK
        if self.control_mode == 'FK':
            try:
                nuevo_valor = self.var_angulos[index].get()
                if 0 <= nuevo_valor <= 180:
                    self.sliders_list[index].set(nuevo_valor)
                    
                    # --- NUEVO: Enviar también en modo en vivo ---
                    if (self.fk_live_mode_enabled and 
                        self.serial.is_open()):
                        
                        # No necesitamos throttling aquí, es un evento 'Enter'
                        self.enviar_angulos_fk()
                else:
                    messagebox.showwarning("Valor Inválido", "El ángulo debe estar entre 0 y 180 grados.")
                    self.var_angulos[index].set(round(self.sliders_list[index].get(), 2))
            except ValueError:
                messagebox.showerror("Error de Entrada", "Por favor, introduce un número válido.")
                self.var_angulos[index].set(round(self.sliders_list[index].get(), 2))

    def _update_fk_button_state(self):
        # --- LÓGICA CORREGIDA ---
        # El botón de enviar FK ahora es solo un indicador.
        # Siempre está deshabilitado en modo FK porque el control es 'en vivo'.
        if self.control_mode == 'FK':
            self.btn_enviar_angulos.config(state='disabled', text="Modo FK 'en vivo' (Automático)")
        else:
            self.btn_enviar_angulos.config(state='disabled', text="Mover a estos Ángulos (A)")

    # ==========================
    # Callbacks de Envío de Comandos
    # ==========================

    def enviar_angulos_fk(self):
        """ (RENOMBRADO) Envía los 5 ángulos actuales de los widgets FK. """
        if not self.serial.is_open(): return
        try:
            angulos = [var.get() for var in self.var_angulos]
            mensaje = "A," + ",".join([f"{angulo:.2f}" for angulo in angulos]) + "\n"
            self.serial.send(mensaje)
            self.movimiento_activo = True
            
            # Actualizamos el label, pero con 'Vivo' para diferenciar
            self.lbl_enviado.config(text=f"Ángulos (A-Vivo) enviados: {', '.join([f'{angulo:.2f}°' for angulo in angulos])}")
        except Exception as e:
            self.on_serial_log(f"Error enviando ángulo (vivo): {e}")

    def _get_ik_params(self):
        Px = self.var_ik_x.get(); Py = self.var_ik_y.get(); Pz = self.var_ik_z.get()
        orientacion_str = self.combo_orientacion.get()
        V_vec = {"Adelante (+X)": (1,0,0), "Atrás (-X)": (-1,0,0),
                 "Arriba (+Z)": (0,0,1), "Abajo (-Z)": (0,0,-1),
                 "Derecha (+Y)": (0,1,0), "Izquierda (-Y)": (0,-1,0)}
        (Vx, Vy, Vz) = V_vec.get(orientacion_str, (0,0,1))
        align_str = self.combo_alinear.get()
        AlignAxis = 1.0 if align_str == "Alinear a Eje Y" else 0.0
        Desfase = self.var_ik_desfase.get()
        return [Px, Py, Pz, Vx, Vy, Vz, AlignAxis, Desfase]

    def enviar_comando_ik_muñeca(self):
        if not self.serial.is_open(): return
        try:
            params = self._get_ik_params() # 8 params
            mensaje = f"G,{','.join([f'{p:.2f}' for p in params])}\n"
            self.serial.send(mensaje)
            self.movimiento_activo = True
            self.lbl_enviado.config(text=f"IK (G) enviado: P / V / Align")
        except Exception as e:
            self.on_serial_log(f"Error enviando IK (G): {e}")

    def enviar_comando_ik_lineal(self):
        if not self.serial.is_open(): return
        try:
            params = self._get_ik_params() # 8 params
            Duracion = self.var_ik_duracion.get()
            if Duracion < 0.1: Duracion = 0.1
            params.append(Duracion) # 9no param
            
            mensaje = f"L,{','.join([f'{p:.2f}' for p in params])}\n"
            self.serial.send(mensaje)
            self.movimiento_activo = True
            self.lbl_enviado.config(text=f"Lineal (L) enviado: P / V / Align / Dur")
        except Exception as e:
            self.on_serial_log(f"Error enviando IK (L): {e}")

    # ==========================
    # Callbacks de Programa
    # ==========================

    def _add_program_step(self, command_str, display_str):
        """Helper para añadir un paso al ESP32 y a la UI local."""
        # Enviar al ESP32
        self.serial.send(command_str + '\n')
        
        # Añadir a la lista de comandos local (para el debug y exportar)
        self.program_command_list.append(command_str)
        
        # Añadir a la lista de la UI
        step_num = len(self.program_command_list)
        self.program_listbox.insert(tk.END, f"PASO {step_num}: {display_str}")
        self.program_listbox.yview(tk.END) # Auto-scroll


    def _record_step(self):
        """Graba el paso actual (A, G, o L)"""
        if not self.serial.is_open():
            messagebox.showwarning("Error", "No está conectado al robot.")
            return

        cmd = ""
        display = ""
        
        if self.control_mode == 'FK':
            angulos = [var.get() for var in self.var_angulos]
            params_str = ",".join([f"{a:.2f}" for a in angulos])
            cmd = f"R,A,{params_str}"
            display = "Mover Ángulo (A)"
            
        elif self.control_mode == 'IK':
            params = self._get_ik_params() # 8 params
            params_str = ",".join([f"{p:.2f}" for p in params])
            cmd = f"R,G,{params_str}"
            display = f"Mover IK (G) P({params[0]:.1f},{params[1]:.1f},{params[2]:.1f})"
            
        elif self.control_mode == 'L':
            params = self._get_ik_params() # 8 params
            Duracion = self.var_ik_duracion.get()
            if Duracion < 0.1: Duracion = 0.1
            params.append(Duracion) # 9no param
            params_str = ",".join([f"{p:.2f}" for p in params])
            cmd = f"R,L,{params_str}"
            display = f"Mover Lineal (L) P({params[0]:.1f},{params[1]:.1f},{params[2]:.1f}) @ {Duracion:.1f}s"
            
        else:
            messagebox.showerror("Error", "Modo de control desconocido.")
            return
            
        # Llamar al helper
        self._add_program_step(cmd, display)

    def _record_wait_step(self):
        """Graba un paso de Pausa (Wait)."""
        if not self.serial.is_open():
            messagebox.showwarning("Error", "No está conectado al robot.")
            return
        
        try:
            duration = self.var_wait_duration.get()
            if duration <= 0:
                messagebox.showwarning("Inválido", "La duración debe ser > 0.")
                return
                
            cmd = f"R,W,{duration:.2f}"
            display = f"Pausa (W) {duration:.2f}s"
            self._add_program_step(cmd, display)
        
        except Exception as e:
            messagebox.showerror("Error", f"Error de entrada: {e}")

    def _record_digital_step(self):
        """Graba un paso de Salida Digital (Digital Out)."""
        if not self.serial.is_open():
            messagebox.showwarning("Error", "No está conectado al robot.")
            return
        
        try:
            pin = self.var_do_pin.get()
            state_str = self.var_do_state.get()
            state_val = 1.0 if state_str == "ON" else 0.0
            
            if pin < 0:
                 messagebox.showwarning("Inválido", "El número de Pin no puede ser negativo.")
                 return
                 
            cmd = f"R,D,{pin:.0f},{state_val:.1f}"
            display = f"Salida (D) Pin {pin} -> {state_str}"
            self._add_program_step(cmd, display)
        
        except Exception as e:
            messagebox.showerror("Error", f"Error de entrada: {e}")

    def _clear_program(self):
        """Limpia el programa en el ESP32 y en la UI."""
        if messagebox.askyesno("Confirmar", "¿Limpiar el programa en la memoria RAM del robot?"):
            self.serial.send("C\n")
            # Limpiar la UI y la lista local al mismo tiempo
            self.program_command_list.clear()
            self.program_listbox.delete(0, tk.END)
            self.var_program_debug.set("Programa limpiado.")

    def _save_program(self):
        """Envía el comando para guardar de RAM a EEPROM."""
        if messagebox.askyesno("Confirmar", "¿Guardar el programa actual en la EEPROM? (Sobrescribirá el anterior)"):
            self.serial.send("S\n")

    def _play_program(self):
        """Envía el comando para reproducir el programa."""
        self.is_playing = True
        self.serial.send("P\n")

    def _stop_program(self):
        """Envía el comando para detener la reproducción."""
        self.serial.send("X\n")
        self.is_playing = False

    # --- NUEVAS FUNCIONES DE IMPORTAR/EXPORTAR ---

    def _format_command_for_display(self, cmd_str):
        """Helper para convertir un comando R,W,1.5 en un string legible."""
        try:
            parts = cmd_str.split(',')
            if len(parts) < 2:
                return "Comando Inválido"
            
            move_type = parts[1]
            if move_type == 'A':
                return "Mover Ángulo (A)"
            elif move_type == 'G':
                return f"Mover IK (G) P({parts[2]},{parts[3]},{parts[4]})"
            elif move_type == 'L':
                return f"Mover Lineal (L) P({parts[2]},{parts[3]},{parts[4]}) @ {parts[10]}s"
            elif move_type == 'W':
                return f"Pausa (W) {parts[2]}s"
            elif move_type == 'D':
                state_str = "ON" if parts[3] == "1.0" else "OFF"
                return f"Salida (D) Pin {parts[2]} -> {state_str}"
            else:
                return "Comando Desconocido"
        except Exception as e:
            return f"Error de parseo: {e}"

    def _export_program(self):
        """Guarda la lista de comandos local en un archivo .txt."""
        if not self.program_command_list:
            messagebox.showwarning("Exportar", "No hay ningún programa en la memoria para exportar.")
            return
            
        filepath = filedialog.asksaveasfilename(
            defaultextension=".txt",
            filetypes=[("Programas de Robot", "*.txt"), ("Todos los archivos", "*.*")],
            title="Guardar programa como..."
        )
        
        if not filepath:
            return # El usuario canceló
            
        try:
            with open(filepath, 'w') as f:
                for command in self.program_command_list:
                    f.write(command + '\n')
            messagebox.showinfo("Exportar", f"¡Programa guardado con éxito en\n{filepath}!")
        except Exception as e:
            messagebox.showerror("Error al Exportar", f"No se pudo guardar el archivo: {e}")

    def _import_program(self):
        """Carga un programa desde un .txt y lo envía al robot."""
        if not self.serial.is_open():
            messagebox.showwarning("Error", "Debe conectarse al robot primero.")
            return

        if not messagebox.askyesno("Importar", "Esto limpiará el programa actual en el robot y en la UI. ¿Continuar?"):
            return

        filepath = filedialog.askopenfilename(
            filetypes=[("Programas de Robot", "*.txt"), ("Todos los archivos", "*.*")],
            title="Abrir programa..."
        )
        
        if not filepath:
            return # El usuario canceló
            
        try:
            with open(filepath, 'r') as f:
                commands = f.readlines()
            
            # Limpiar todo primero
            self._clear_program()
            time.sleep(0.1) # Darle al ESP32 un momento para procesar 'C'
            
            # Enviar los nuevos comandos uno por uno
            for line in commands:
                cmd = line.strip()
                if cmd and cmd.startswith("R,"):
                    display = self._format_command_for_display(cmd)
                    self._add_program_step(cmd, display)
                    time.sleep(0.05) # Drip-feed para no saturar el buffer serial
                    
            messagebox.showinfo("Importar", f"¡Programa importado con {len(commands)} pasos!")
            
        except Exception as e:
            messagebox.showerror("Error al Importar", f"No se pudo leer el archivo: {e}")


    def _on_program_step_select(self, event):
        """Se llama cuando el usuario hace clic en un paso del programa."""
        selected_indices = self.program_listbox.curselection()
        if not selected_indices:
            return # No hay nada seleccionado
            
        try:
            idx = selected_indices[0]
            # Muestra el comando de nuestra lista local en el label de debug
            command_str = self.program_command_list[idx]
            self.var_program_debug.set(command_str)
        except IndexError:
            self.var_program_debug.set("Error: Desincronización de lista.")
        except Exception as e:
            self.var_program_debug.set(f"Error: {e}")


    # ==================================
    # Creación de la UI (Método largo)
    # ==================================
    
    def create_ui(self):
        """Crea todos los widgets de la interfaz gráfica."""
        
        # --- CONFIGURACIÓN DE LA NUEVA CUADRÍCULA DE 3 COLUMNAS ---
        self.root.grid_columnconfigure(0, weight=1, minsize=500) # Izquierda (Controles)
        self.root.grid_columnconfigure(1, weight=2, minsize=200) # Centro (Visualizador)
        self.root.grid_columnconfigure(2, weight=1, minsize=350) # Derecha (Programa/Logs)
        self.root.grid_rowconfigure(0, weight=1)

        # --- COLUMNA 0: FRAME IZQUIERDA (Controles) ---
        frame_izquierda = tk.Frame(self.root, borderwidth=2, relief="groove")
        frame_izquierda.grid(row=0, column=0, sticky="nsew", padx=5, pady=5)
        frame_izquierda.grid_columnconfigure(1, weight=1)
        
        # (El código de frame_izquierda: Comunicación, FK, IK... es idéntico)
        frame_comunicacion = tk.Frame(frame_izquierda)
        frame_comunicacion.grid(row=0, column=0, columnspan=3, pady=10, sticky="ew")
        tk.Label(frame_comunicacion, text="Control de Conexión Serial", font=('Arial', 10, 'bold')).pack(side=tk.TOP)
        self.combo_puertos = ttk.Combobox(frame_comunicacion, state="readonly", width=15)
        self.combo_puertos.pack(side=tk.LEFT, padx=5)
        ttk.Button(frame_comunicacion, text="🔄", width=3, command=self.listar_puertos).pack(side=tk.LEFT, padx=2)
        self.btn_conectar = tk.Button(frame_comunicacion, text="Conectar", bg="lightgreen", command=self.conectar_serial)
        self.btn_conectar.pack(side=tk.LEFT, padx=5)
        ttk.Separator(frame_izquierda, orient='horizontal').grid(row=1, column=0, columnspan=3, sticky='ew', pady=10)
        tk.Label(frame_izquierda, text="Control por Ángulos (FK)", font=('Arial', 10, 'bold')).grid(row=2, column=0, columnspan=3, pady=5)
        tk.Label(frame_izquierda, text="Sliders").grid(row=3, column=1)
        tk.Label(frame_izquierda, text="Manual (Grados)").grid(row=3, column=2)
        nombres_angulos = ["Cintura (A1):", "Hombro (A2):", "Codo (A3):", "Muñeca (A4):", "Herramienta (A5):"]
        for i in range(5):
            tk.Label(frame_izquierda, text=nombres_angulos[i]).grid(row=4 + i, column=0, padx=10, pady=5, sticky="w")
            slider = ttk.Scale(frame_izquierda, from_=0, to=180, orient="horizontal", command=lambda val, idx=i: self.on_slider_move(val, idx), value=90)
            slider.grid(row=4 + i, column=1, padx=5, pady=5, sticky="ew")
            entry = ttk.Entry(frame_izquierda, width=8, textvariable=self.var_angulos[i])
            entry.bind('<Return>', lambda event, idx=i: self.on_entry_change(event, idx))
            entry.grid(row=4 + i, column=2, padx=10, pady=5, sticky="w")
            self.sliders_list.append(slider)
            self.entries_list.append(entry)
            
        # --- MODIFICADO: Botón FK ahora es solo un indicador ---
        self.btn_enviar_angulos = tk.Button(frame_izquierda, text="Modo FK 'en vivo' (Automático)", bg="lightgray", command=None, state='disabled')
        self.btn_enviar_angulos.grid(row=9, column=0, columnspan=3, pady=5)
        
        ttk.Separator(frame_izquierda, orient='horizontal').grid(row=10, column=0, columnspan=3, sticky='ew', pady=10)
        tk.Label(frame_izquierda, text="Cinemática Inversa y Lineal", font=('Arial', 10, 'bold')).grid(row=11, column=0, columnspan=3, pady=5)
        tk.Label(frame_izquierda, text="Pos X (Adelante):").grid(row=12, column=0, sticky='w', padx=10, pady=2)
        entry_x = ttk.Entry(frame_izquierda, width=10, textvariable=self.var_ik_x)
        entry_x.grid(row=12, column=1, columnspan=2, sticky='w', padx=5)
        tk.Label(frame_izquierda, text="Pos Y (Lado):").grid(row=13, column=0, sticky='w', padx=10, pady=2)
        entry_y = ttk.Entry(frame_izquierda, width=10, textvariable=self.var_ik_y)
        entry_y.grid(row=13, column=1, columnspan=2, sticky='w', padx=5)
        tk.Label(frame_izquierda, text="Pos Z (Arriba):").grid(row=14, column=0, sticky='w', padx=10, pady=2)
        entry_z = ttk.Entry(frame_izquierda, width=10, textvariable=self.var_ik_z)
        entry_z.grid(row=14, column=1, columnspan=2, sticky='w', padx=5)
        tk.Label(frame_izquierda, text="Apuntar Herramienta:").grid(row=15, column=0, sticky='w', padx=10, pady=2)
        orientaciones_list = ["Adelante (+X)", "Atrás (-X)", "Arriba (+Z)", "Abajo (-Z)", "Derecha (+Y)", "Izquierda (-Y)"]
        self.combo_orientacion = ttk.Combobox(frame_izquierda, values=orientaciones_list, state="readonly", width=15)
        self.combo_orientacion.grid(row=15, column=1, columnspan=2, padx=5, pady=5, sticky="w")
        self.combo_orientacion.current(2)
        tk.Label(frame_izquierda, text="Alinear Giro a:").grid(row=16, column=0, sticky='w', padx=10, pady=2)
        alinear_list = ["Alinear a Eje X", "Alinear a Eje Y"]
        self.combo_alinear = ttk.Combobox(frame_izquierda, values=alinear_list, state="readonly", width=15)
        self.combo_alinear.grid(row=16, column=1, columnspan=2, padx=5, pady=5, sticky="w")
        self.combo_alinear.current(0)
        tk.Label(frame_izquierda, text="Desfase Giro (°):").grid(row=17, column=0, sticky='w', padx=10, pady=2)
        entry_desfase = ttk.Entry(frame_izquierda, width=10, textvariable=self.var_ik_desfase)
        entry_desfase.grid(row=17, column=1, columnspan=2, sticky='w', padx=5)
        tk.Label(frame_izquierda, text="Duración (s) [Lineal]:").grid(row=18, column=0, sticky='w', padx=10, pady=2)
        entry_duracion = ttk.Entry(frame_izquierda, width=10, textvariable=self.var_ik_duracion)
        entry_duracion.grid(row=18, column=1, columnspan=2, sticky='w', padx=5)
        self.btn_enviar_ik_muñeca = tk.Button(frame_izquierda, text="Mover a Pose (IK)", bg="lightgreen", command=self.enviar_comando_ik_muñeca)
        self.btn_enviar_ik_lineal = tk.Button(frame_izquierda, text="Mover a Pose (Lineal)", bg="lightcoral", command=self.enviar_comando_ik_lineal)
        tk.Label(frame_izquierda, text="").grid(row=20, column=0)
        ttk.Separator(frame_izquierda, orient='horizontal').grid(row=21, column=0, columnspan=3, sticky='ew', pady=10)
        tk.Label(frame_izquierda, text="Modo de Control:", font=('Arial', 10, 'bold')).grid(row=22, column=0, sticky='w', padx=10)
        control_modes_list = ["Control Manual (FK)", "Cinemática Inversa (IK)", "Movimiento Lineal (L)"]
        self.combo_control_mode = ttk.Combobox(frame_izquierda, values=control_modes_list, state="readonly", width=25)
        self.combo_control_mode.grid(row=22, column=1, columnspan=2, padx=5, pady=5, sticky="w")
        self.combo_control_mode.current(0)
        self.combo_control_mode.bind("<<ComboboxSelected>>", self.on_control_mode_change)
        self.btn_toggle_graph_mode = tk.Button(frame_izquierda, text="Gráfico: Escribiendo (Sliders)", bg="lightcyan", command=self.toggle_graph_mode)
        self.btn_toggle_graph_mode.grid(row=23, column=0, columnspan=3, pady=5, sticky='ew')
        self.lbl_enviado = tk.Label(frame_izquierda, text="Ángulos enviados: ---")
        self.lbl_enviado.grid(row=24, column=0, columnspan=3, pady=5)
        self.fk_widgets = self.sliders_list + self.entries_list
        self.ik_lin_fields_widgets = [entry_x, entry_y, entry_z, self.combo_orientacion, self.combo_alinear, entry_desfase]
        self.lin_only_widgets = [entry_duracion]
        # --- FIN DE FRAME IZQUIERDA ---


        # --- COLUMNA 1: FRAME CENTRO (Visualizador) ---
        frame_centro = tk.Frame(self.root, borderwidth=2, relief="groove")
        frame_centro.grid(row=0, column=1, sticky="nsew", padx=5, pady=5)
        frame_centro.grid_columnconfigure(0, weight=1)
        frame_centro.grid_rowconfigure(0, weight=3) # Gráfico
        frame_centro.grid_rowconfigure(1, weight=0) # Detalles
        
        frame_estado = tk.Frame(frame_centro)
        frame_estado.grid(row=0, column=0, sticky="new", pady=5)
        tk.Label(frame_estado, text="Estado de la Conexión", font=('Arial', 10, 'bold')).pack(side=tk.TOP, pady=5)
        self.lbl_estado = tk.Label(frame_centro, text="Estado: DESCONECTADO", fg="red")
        self.lbl_estado.grid(row=0, column=0, sticky="n", pady=40)
        fig = Figure(figsize=(5, 4), dpi=100)
        ax = fig.add_subplot(111, projection='3d')
        self.visualizer = RobotVisualizer(ax)
        self.canvas = FigureCanvasTkAgg(fig, master=frame_centro)
        canvas_widget = self.canvas.get_tk_widget()
        canvas_widget.grid(row=0, column=0, sticky="nsew", padx=5, pady=(70, 5))
        frame_detalles = tk.Frame(frame_centro)
        frame_detalles.grid(row=1, column=0, sticky="ew", padx=5, pady=5)
        tk.Label(frame_detalles, text="Datos de Telemetría (Recibidos del ESP32)", font=('Arial', 10, 'bold')).pack(pady=5)
        self.lbl_ang_actual = tk.Label(frame_detalles, text="Ángulos (A1-A5): ---")
        self.lbl_ang_actual.pack()
        self.lbl_pos = tk.Label(frame_detalles, text="Posición (X,Y,Z): ---")
        self.lbl_pos.pack()
        self.lbl_ori = tk.Label(frame_detalles, text="Orientación (Rx,Ry,Rz): ---")
        self.lbl_ori.pack()
        # --- FIN DE FRAME CENTRO ---


        # --- COLUMNA 2: FRAME DERECHA (Programa y Logs) ---
        frame_derecha_tabs = tk.Frame(self.root, borderwidth=2, relief="groove")
        frame_derecha_tabs.grid(row=0, column=2, sticky="nsew", padx=5, pady=5)
        frame_derecha_tabs.grid_columnconfigure(0, weight=1)
        frame_derecha_tabs.grid_rowconfigure(0, weight=1)

        self.notebook = ttk.Notebook(frame_derecha_tabs)
        self.notebook.grid(row=0, column=0, sticky="nsew", padx=5, pady=5)
        
        # --- PESTAÑA 1: PROGRAMA (MODIFICADA) ---
        tab_program = tk.Frame(self.notebook)
        self.notebook.add(tab_program, text='Programa')
        tab_program.grid_columnconfigure(0, weight=1)
        tab_program.grid_rowconfigure(1, weight=1) # Lista de pasos
        
        tk.Label(tab_program, text="Gestor de Programa", font=('Arial', 10, 'bold')).grid(row=0, column=0, pady=5, columnspan=2)

        # Frame para la lista y scrollbar (row=1)
        frame_lista_programa = tk.Frame(tab_program)
        frame_lista_programa.grid(row=1, column=0, sticky="nsew", columnspan=2, padx=5, pady=5)
        frame_lista_programa.grid_columnconfigure(0, weight=1)
        frame_lista_programa.grid_rowconfigure(0, weight=1)
        
        prog_scrollbar = ttk.Scrollbar(frame_lista_programa, orient="vertical")
        prog_scrollbar.grid(row=0, column=1, sticky="ns")
        self.program_listbox = tk.Listbox(frame_lista_programa, height=10, yscrollcommand=prog_scrollbar.set, font=("Courier New", 9))
        self.program_listbox.grid(row=0, column=0, sticky="nsew")
        prog_scrollbar.config(command=self.program_listbox.yview)
        
        # Bindea el evento de selección a la nueva función
        self.program_listbox.bind('<<ListboxSelect>>', self._on_program_step_select)

        # --- NUEVO WIDGET: VISOR DE DEBUG (row=2) ---
        frame_debug = ttk.LabelFrame(tab_program, text="Detalle del Paso (Debug)")
        frame_debug.grid(row=2, column=0, sticky="ew", columnspan=2, padx=5, pady=5)
        
        lbl_debug = tk.Label(frame_debug, textvariable=self.var_program_debug, font=("Courier New", 9), anchor="w")
        lbl_debug.pack(fill="x", padx=5, pady=5)
        # --- FIN DE NUEVO WIDGET ---

        # Frame para botones de control (Play/Stop)
        frame_program_controls = tk.Frame(tab_program)
        frame_program_controls.grid(row=3, column=0, sticky="ew", columnspan=2, pady=5) # -> row=3
        
        self.btn_play_program = tk.Button(frame_program_controls, text="▶ Play", bg="lightgreen", command=self._play_program)
        self.btn_play_program.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=2)
        
        self.btn_stop_program = tk.Button(frame_program_controls, text="■ Stop", bg="salmon", command=self._stop_program, state="disabled")
        self.btn_stop_program.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=2)
        
        # Frame para botones de grabación (Movimiento)
        frame_program_record = tk.Frame(tab_program)
        frame_program_record.grid(row=4, column=0, sticky="ew", columnspan=2, pady=2) # -> row=4
        
        self.btn_record_step = tk.Button(frame_program_record, text="⏺ Grabar Paso (A/G/L)", bg="lightblue", command=self._record_step)
        self.btn_record_step.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=2)

        # Frame para Pausa (W)
        frame_program_wait = tk.Frame(tab_program)
        frame_program_wait.grid(row=5, column=0, sticky="ew", columnspan=2, pady=2) # -> row=5
        
        self.btn_record_wait = tk.Button(frame_program_wait, text="⏺ Grabar Pausa (W)", bg="lightgray", command=self._record_wait_step)
        self.btn_record_wait.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=2)
        
        tk.Label(frame_program_wait, text="Dur (s):").pack(side=tk.LEFT, padx=(5,0))
        entry_wait_dur = ttk.Entry(frame_program_wait, width=5, textvariable=self.var_wait_duration)
        entry_wait_dur.pack(side=tk.LEFT, padx=(0,5))
        
        # Frame para Salida Digital (D)
        frame_program_digital = tk.Frame(tab_program)
        frame_program_digital.grid(row=6, column=0, sticky="ew", columnspan=2, pady=2) # -> row=6

        self.btn_record_digital = tk.Button(frame_program_digital, text="⏺ Grabar Salida (D)", bg="lightgray", command=self._record_digital_step)
        self.btn_record_digital.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=2)
        
        tk.Label(frame_program_digital, text="Pin:").pack(side=tk.LEFT, padx=(5,0))
        entry_do_pin = ttk.Entry(frame_program_digital, width=4, textvariable=self.var_do_pin)
        entry_do_pin.pack(side=tk.LEFT, padx=(0,5))
        
        combo_do_state = ttk.Combobox(frame_program_digital, values=["ON", "OFF"], width=5, textvariable=self.var_do_state, state="readonly")
        combo_do_state.pack(side=tk.LEFT, padx=5)

        # Frame para botones de gestión
        frame_program_manage = tk.Frame(tab_program)
        frame_program_manage.grid(row=7, column=0, sticky="ew", columnspan=2, pady=5) # -> row=7

        self.btn_clear_program = tk.Button(frame_program_manage, text="Limpiar RAM", command=self._clear_program)
        self.btn_clear_program.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=2)
        
        self.btn_save_program = tk.Button(frame_program_manage, text="Guardar en EEPROM", command=self._save_program)
        self.btn_save_program.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=2)
        
        # --- NUEVO FRAME: IMPORTAR/EXPORTAR ---
        frame_import_export = tk.Frame(tab_program)
        frame_import_export.grid(row=8, column=0, sticky="ew", columnspan=2, pady=5) # -> row=8

        self.btn_import_program = tk.Button(frame_import_export, text="Importar (.txt)", command=self._import_program)
        self.btn_import_program.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=2)

        self.btn_export_program = tk.Button(frame_import_export, text="Exportar (.txt)", command=self._export_program)
        self.btn_export_program.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=2)
        
        
        # --- PESTAÑA 2: MONITOR SERIAL ---
        tab_serial = tk.Frame(self.notebook)
        self.notebook.add(tab_serial, text='Monitor Serial')
        tab_serial.grid_columnconfigure(0, weight=1)
        tab_serial.grid_rowconfigure(1, weight=1)

        frame_log_controls = tk.Frame(tab_serial)
        frame_log_controls.grid(row=0, column=0, sticky="ew")
        tk.Label(frame_log_controls, text="Monitor Serial (Debug ESP32)", font=('Arial', 10, 'bold')).pack(side=tk.LEFT, pady=5, padx=5)
        self.btn_toggle_log_mode = tk.Button(frame_log_controls, text="Log: Debug Only", bg="lightgray", command=self.toggle_log_mode, height=1)
        self.btn_toggle_log_mode.pack(side=tk.RIGHT, pady=5, padx=5)
        
        log_frame_interno = tk.Frame(tab_serial)
        log_frame_interno.grid(row=1, column=0, sticky="nsew", padx=5, pady=5)
        log_frame_interno.grid_columnconfigure(0, weight=1)
        log_frame_interno.grid_rowconfigure(0, weight=1)
        
        log_scrollbar = ttk.Scrollbar(log_frame_interno, orient="vertical")
        log_scrollbar.grid(row=0, column=1, sticky="ns")
        self.log_listbox = tk.Listbox(log_frame_interno, height=6, yscrollcommand=log_scrollbar.set, font=("Courier New", 9))
        self.log_listbox.grid(row=0, column=0, sticky="nsew")
        log_scrollbar.config(command=self.log_listbox.yview)
        # --- FIN DE FRAME DERECHA ---

    # ==========================
    # Manejo del Cierre
    # ==========================

    def on_closing(self):
        """Se llama al cerrar la ventana."""
        self.serial.disconnect()
        self.root.destroy()