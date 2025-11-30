# main.py
import tkinter as tk
from app import RobotApp # Importamos la clase principal de la aplicación

if __name__ == "__main__":
    """
    Punto de entrada principal del programa.
    """
    root = tk.Tk()  # Crea la ventana raíz de Tkinter
    app = RobotApp(root)  # Crea una instancia de nuestra aplicación
    
    # Inicia el bucle principal de Tkinter (mainloop)
    # y el bucle de actualización de la UI.
    app.run()