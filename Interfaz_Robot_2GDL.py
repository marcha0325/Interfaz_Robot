import customtkinter as ctk
import tkinter as tk
from tkinter import messagebox
from PIL import Image
import matplotlib.pyplot as plt
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
import numpy as np
from scipy.integrate import solve_ivp
import serial
import roboticstoolbox as rtb
import os
import sys

# --- Configuración global del tema ---
# Usamos un tema claro para mantener la estética de la presentación
ctk.set_appearance_mode("light") 
ctk.set_default_color_theme("dark-blue") 

def obtener_ruta_recurso(ruta_relativa):
    """Obtiene la ruta absoluta al recurso, funciona para el entorno de desarrollo y para PyInstaller"""
    try:
        # PyInstaller crea una carpeta temporal en sys._MEIPASS
        ruta_base = sys._MEIPASS
    except Exception:
        ruta_base = os.path.abspath(".")
    return os.path.join(ruta_base, ruta_relativa)

class InterfazBRADA(ctk.CTk):
    def __init__(self):
        super().__init__()
        
        # Configuración de la ventana principal
        self.title("BRADA - Universidad Politécnica de Sinaloa")
        self.geometry("950x600")

        self.protocol("WM_DELETE_WINDOW", self.cerrar_interfaz)


        # Datos extraídos del ensamble (Conversión al Sistema Internacional)
        m_total = 1.21874 
        m_link = m_total / 3.0  # Distribución equitativa de masa en las articulaciones
        
        r_com = [-0.0058, -0.1025, 0.0019] # Centro de masa en metros
        
        # Inercias en el centro de masa (kg*m^2)
        I_xx = 0.013444
        I_yy = 0.009258
        I_zz = 0.010276
        
        # Parámetros DH estructurales (con variable d1=2 y a1=2) acoplados a la física
        self.robot = rtb.DHRobot([
            rtb.RevoluteDH(d=2, a=2, alpha=np.pi/2, m=m_link, r=r_com, I=[I_xx, I_yy, I_zz]),
            rtb.RevoluteDH(d=0, a=6, alpha=0,       m=m_link, r=r_com, I=[I_xx, I_yy, I_zz]),
            rtb.RevoluteDH(d=0, a=4, alpha=0,       m=m_link, r=r_com, I=[I_xx, I_yy, I_zz])
        ], name="Brazo BRADA", gravity=[0, 0, 9.81])
        
        # Colores extraídos del diseño
        self.azul_upsin = "#0B3D6E" # Azul oscuro del logo
        self.rojo_acento = "#D32F2F" # Rojo para títulos y alertas
        self.fondo_paneles = "#FFFFFF" # Paneles blancos
        self.fondo_app = "#EAF1F8" # Azul muy claro para el fondo principal
        
        self.configure(fg_color=self.fondo_app)
        self.serial_dspic = None

        self.crear_interfaz()

    def crear_interfaz(self):
        # ==========================================
        # PANEL IZQUIERDO (Conexión y Controles)
        # ==========================================
        panel_izq = ctk.CTkFrame(self, fg_color=self.fondo_paneles, corner_radius=15, width=250, height=560)
        panel_izq.place(x=20, y=20)

        # Botón de conexión con diseño moderno
        self.btn_conectar = ctk.CTkButton(panel_izq, text="Conectar UART", 
                                          fg_color=self.azul_upsin, hover_color="#082A4D",
                                          command=self.conectar_dspic)
        self.btn_conectar.pack(pady=(20, 10), padx=20, fill="x")

        # Indicador LED (Canvas de Tkinter normal integrado)
        self.canvas_led = tk.Canvas(panel_izq, width=24, height=24, bg=self.fondo_paneles, highlightthickness=0)
        self.led = self.canvas_led.create_oval(2, 2, 22, 22, fill="gray", outline="")
        self.canvas_led.pack(pady=5)

        self.btn_enviar = ctk.CTkButton(panel_izq, text="Enviar a dsPIC", 
                                        fg_color=self.azul_upsin,
                                        command=self.enviar_datos)
        self.btn_enviar.pack(pady=10, padx=20, fill="x")

        self.btn_home = ctk.CTkButton(panel_izq, text="Home", 
                                      fg_color="transparent", border_width=2, text_color=self.azul_upsin,
                                      border_color=self.azul_upsin)
        self.btn_home.pack(pady=10, padx=20, fill="x")

        # Separador visual
        ctk.CTkFrame(panel_izq, height=2, fg_color="#E0E0E0").pack(fill="x", padx=20, pady=15)

        # Entradas XYZ modernas
        for eje in ["X", "Y", "Z"]:
            frame_eje = ctk.CTkFrame(panel_izq, fg_color="transparent")
            frame_eje.pack(pady=5, padx=20, fill="x")
            ctk.CTkLabel(frame_eje, text=eje, font=("Arial", 14, "bold"), text_color=self.azul_upsin).pack(side="left", padx=(0,10))
            ctk.CTkEntry(frame_eje, height=28).pack(side="right", expand=True, fill="x")

        # Sliders Articulares
        ctk.CTkLabel(panel_izq, text="Control Articular", font=("Arial", 14, "bold"), text_color=self.azul_upsin).pack(pady=(15, 5))
        
        # --- Q1 ---
        self.lbl_val_q1 = ctk.CTkLabel(panel_izq, text="Q1: 0°", text_color=self.azul_upsin, font=("Arial", 12, "bold"))
        self.lbl_val_q1.pack(pady=(5, 0))
        
        # Cambiamos los límites a -175 y 175
        self.slider_q1 = ctk.CTkSlider(panel_izq, from_=-175, to=175, 
                                       button_color=self.azul_upsin, progress_color=self.azul_upsin,
                                       command=self.actualizar_q1)
        self.slider_q1.pack(pady=(0, 10), padx=20)
        self.slider_q1.set(0)

        # --- Q2 ---
        self.lbl_val_q2 = ctk.CTkLabel(panel_izq, text="Q2: 0°", text_color=self.azul_upsin, font=("Arial", 12, "bold"))
        self.lbl_val_q2.pack(pady=(5, 0))
        
        # Cambiamos los límites a -175 y 175
        self.slider_q2 = ctk.CTkSlider(panel_izq, from_=-175, to=175, 
                                       button_color=self.azul_upsin, progress_color=self.azul_upsin,
                                       command=self.actualizar_q2)
        self.slider_q2.pack(pady=(0, 10), padx=20)
        self.slider_q2.set(0)

        # --- Q3 ---
        self.lbl_val_q3 = ctk.CTkLabel(panel_izq, text="Q3: 0°", text_color=self.azul_upsin, font=("Arial", 12, "bold"))
        self.lbl_val_q3.pack(pady=(5, 0))
        
        # Cambiamos los límites a -175 y 175
        self.slider_q3 = ctk.CTkSlider(panel_izq, from_=-175, to=175, 
                                       button_color=self.azul_upsin, progress_color=self.azul_upsin,
                                       command=self.actualizar_q3)
        self.slider_q3.pack(pady=(0, 10), padx=20)
        self.slider_q3.set(0)


        # ==========================================
        # PANEL CENTRAL (Logo y Gráfica)
        # ==========================================
        panel_centro = ctk.CTkFrame(self, fg_color="transparent", width=420, height=560)
        panel_centro.place(x=290, y=20)

        # Título en rojo
        lbl_titulo = ctk.CTkLabel(panel_centro, text="Brazo BRADA", 
                                  font=("Arial", 36, "bold"), text_color=self.rojo_acento)
        lbl_titulo.pack(pady=(0, 20))

        # Cargar Logo
        try:
            # Llamamos a la función global sin usar "self."
            ruta_logo = obtener_ruta_recurso("Logo_BRADA.png")
            
            img_logo = Image.open(ruta_logo) 
            logo_ctk = ctk.CTkImage(light_image=img_logo, size=(220, 220))
            lbl_logo = ctk.CTkLabel(panel_centro, image=logo_ctk, text="")
            lbl_logo.pack(pady=10)
        except Exception as e:
            print(f"Error al cargar imagen: {e}")
            ctk.CTkLabel(panel_centro, text="[Espacio para Logo BRADA]").pack(pady=50)

        # Gráfica embebida
        frame_grafica = ctk.CTkFrame(panel_centro, fg_color=self.fondo_paneles, corner_radius=15)
        frame_grafica.pack(pady=20, fill="both", expand=True)
        
        self.fig, self.ax = plt.subplots(figsize=(4, 2.5), facecolor=self.fondo_paneles)
        self.ax.set_facecolor(self.fondo_paneles)
        self.ax.grid(True, linestyle='--', alpha=0.6)
        
        self.canvas_grafica = FigureCanvasTkAgg(self.fig, master=frame_grafica)
        self.canvas_grafica.get_tk_widget().pack(padx=10, pady=10, fill="both", expand=True)


        # ==========================================
        # PANEL DERECHO (Botones de Funciones)
        # ==========================================
        panel_der = ctk.CTkFrame(self, fg_color=self.fondo_paneles, corner_radius=15, width=200, height=560)
        panel_der.place(x=730, y=20)

        ctk.CTkLabel(panel_der, text="Herramientas", font=("Arial", 16, "bold"), text_color=self.azul_upsin).pack(pady=(20, 15))

        # Botones con sus comandos específicos asignados
        ctk.CTkButton(panel_der, text="Cinemática", command=self.calc_cinematica, fg_color=self.fondo_app, text_color=self.azul_upsin, hover_color="#D9E6F2", border_width=1, border_color=self.azul_upsin).pack(pady=8, padx=20, fill="x")
        
        ctk.CTkButton(panel_der, text="Newton-Euler", command=self.calc_newton_euler, fg_color=self.fondo_app, text_color=self.azul_upsin, hover_color="#D9E6F2", border_width=1, border_color=self.azul_upsin).pack(pady=8, padx=20, fill="x")
        
        ctk.CTkButton(panel_der, text="Matrices D", command=self.calc_matrices_d, fg_color=self.fondo_app, text_color=self.azul_upsin, hover_color="#D9E6F2", border_width=1, border_color=self.azul_upsin).pack(pady=8, padx=20, fill="x")
        
        ctk.CTkButton(panel_der, text="Lyapunov", command=self.plot_lyapunov, fg_color=self.fondo_app, text_color=self.azul_upsin, hover_color="#D9E6F2", border_width=1, border_color=self.azul_upsin).pack(pady=8, padx=20, fill="x")

    def actualizar_q1(self, valor):
        self.lbl_val_q1.configure(text=f"Q1: {int(valor)}°")

    def actualizar_q2(self, valor):
        self.lbl_val_q2.configure(text=f"Q2: {int(valor)}°")

    def actualizar_q3(self, valor):
        self.lbl_val_q3.configure(text=f"Q3: {int(valor)}°")

    def cerrar_interfaz(self):
        """Cierra la aplicación limpiamente deteniendo los procesos de fondo."""
        if self.serial_dspic and self.serial_dspic.is_open:
            self.serial_dspic.close() # Cierra el puerto serial si estaba abierto
            
        self.quit()     # Detiene el mainloop
        self.destroy()  # Destruye la ventana y libera la memoria de CustomTkinter

        # --- Funciones de Lógica ---
    def conectar_dspic(self):
        # Lógica de conexión aquí...
        # Para simular conexión exitosa cambiamos el LED a verde
        self.canvas_led.itemconfig(self.led, fill="#4CAF50") 
        print("Conectando al microcontrolador...")

    def enviar_datos(self):
        print(f"Enviando Q1:{self.slider_q1.get()} Q2:{self.slider_q2.get()} Q3:{self.slider_q3.get()}")

        # ==========================================
        # Funciones de Cálculo y Matemáticas
        # ==========================================

    def mostrar_ventana_resultados(self, titulo, texto):
        """Genera una ventana emergente para los resultados de texto con un diseño estético y moderno"""
        ventana = ctk.CTkToplevel(self)
        ventana.title(titulo)
        ventana.geometry("500x500")
        ventana.configure(fg_color=self.fondo_app) # Fondo azul muy claro
        ventana.attributes("-topmost", True) 
        
        # Frame principal para dar efecto de "Tarjeta" central
        frame_principal = ctk.CTkFrame(ventana, fg_color=self.fondo_paneles, corner_radius=15)
        frame_principal.pack(padx=20, pady=20, fill="both", expand=True)
        
        # Título interno destacado en rojo
        lbl_titulo = ctk.CTkLabel(frame_principal, text=titulo.upper(), 
                                  font=("Arial", 18, "bold"), text_color=self.rojo_acento)
        lbl_titulo.pack(pady=(20, 10))
        
        # Línea separadora sutil
        ctk.CTkFrame(frame_principal, height=2, fg_color="#E0E0E0").pack(fill="x", padx=30, pady=(0, 15))
        
        # Área de texto estilizada
        # Usamos la fuente "Consolas" que es más moderna para números y matrices
        txt_area = ctk.CTkTextbox(frame_principal, width=410, height=250, 
                                  font=("Consolas", 13), fg_color="#F8F9FA", 
                                  text_color=self.azul_upsin, corner_radius=10, 
                                  border_width=1, border_color="#D9E6F2")
        txt_area.pack(padx=30, pady=(0, 20), fill="both", expand=True)
        
        # Insertamos el texto y bloqueamos edición
        txt_area.insert("0.0", texto)
        txt_area.configure(state="disabled") 
        
        # Botón de cerrar para mejorar la experiencia de usuario
        btn_cerrar = ctk.CTkButton(frame_principal, text="Cerrar", 
                                   fg_color=self.azul_upsin, hover_color="#082A4D",
                                   font=("Arial", 14, "bold"),
                                   command=ventana.destroy)
        btn_cerrar.pack(pady=(0, 20), padx=30)

    def calc_cinematica(self):
        q = [np.deg2rad(self.slider_q1.get()), 
             np.deg2rad(self.slider_q2.get()), 
             np.deg2rad(self.slider_q3.get())]
        
        T = self.robot.fkine(q)
        
        texto = (f"--- CINEMÁTICA DIRECTA ---\n\n"
                 f"Posición del Efector Final (metros):\n"
                 f"X: {T.t[0]:.2f}\n"
                 f"Y: {T.t[1]:.2f}\n"
                 f"Z: {T.t[2]:.2f}\n\n"
                 f"Matriz de Transformación Homogénea Final:\n"
                 f"{np.round(T.A, 4)}")
        
        self.mostrar_ventana_resultados("Resultados: Cinemática", texto)

    def calc_newton_euler(self):
        q = [np.deg2rad(self.slider_q1.get()), 
             np.deg2rad(self.slider_q2.get()), 
             np.deg2rad(self.slider_q3.get())]
             
        # Se asume estado estático (velocidad y aceleración = 0) para evaluar el peso
        qd = [0, 0, 0]   
        qdd = [0, 0, 0]  
        
        # Algoritmo recursivo de Newton-Euler (Torques gravitacionales)
        tau = self.robot.rne(q, qd, qdd)
        
        texto = (f"--- DINÁMICA POR NEWTON-EULER ---\n\n"
                 f"Torque Articulación 1 (Base)   : {tau[0]:.4f} Nm\n"
                 f"Torque Articulación 2 (Hombro) : {tau[1]:.4f} Nm\n"
                 f"Torque Articulación 3 (Codo)   : {tau[2]:.4f} Nm\n\n"
                 f"(Masa = 1.218 kg, Evaluando sostén de propio peso)")
        
        self.mostrar_ventana_resultados("Resultados: Newton-Euler", texto)

    def calc_matrices_d(self):
        q = [np.deg2rad(self.slider_q1.get()), 
             np.deg2rad(self.slider_q2.get()), 
             np.deg2rad(self.slider_q3.get())]
        
        # Matriz de Inercia del espacio articular D(q)
        D = self.robot.inertia(q)
        
        texto = (f"--- MATRIZ DE INERCIA D(q) ---\n"
                 f"(Integrando Inercia volumétrica CAD)\n\n"
                 f"Diagonal Principal:\n"
                 f"d11: {D[0,0]:.4f}\n"
                 f"d22: {D[1,1]:.4f}\n"
                 f"d33: {D[2,2]:.4f}\n\n"
                 f"Términos Acoplados:\n"
                 f"d12: {D[0,1]:.4f}\n"
                 f"d13: {D[0,2]:.4f}\n"
                 f"d23: {D[1,2]:.4f}")
                 
        self.mostrar_ventana_resultados("Resultados: Matriz D", texto)

    def plot_lyapunov(self):
        # Parámetros del controlador PID de tu interfaz original
        kp = 10
        kd = 6
        
        # Ojo aquí: Usamos el valor nominal de 2 para la variable estructural en la diagonal principal
        M = np.array([[2, 0, 0], 
                      [0, 1, 0], 
                      [0, 0, 2]]) 
        
        # Condiciones iniciales de error y velocidad
        e = [self.slider_q1.get(), self.slider_q2.get(), self.slider_q3.get()]
        v = [-0.1, -0.2, -0.1]
        x0 = e + v
        
        # Ecuación diferencial
        def sistema(t, x):
            return [x[3], x[4], x[5],
                    -kd*x[3] - kp*x[0],
                    -kd*x[4] - kp*x[1],
                    -kd*x[5] - kp*x[2]]
                    
        # Solver ode45 equivalente en Python
        sol = solve_ivp(sistema, [0, 10], x0, t_eval=np.linspace(0, 10, 100))
        
        # Cálculo de Función de Energía de Lyapunov
        V = np.zeros(len(sol.t))
        for i in range(len(sol.t)):
            ei = sol.y[0:3, i]
            vi = sol.y[3:6, i]
            V[i] = 0.5 * np.dot(vi.T, np.dot(M, vi)) + 0.5 * np.dot(ei.T, np.dot(kp * np.eye(3), ei))
            
        # Graficado embebido
        self.ax.clear()
        self.ax.set_facecolor(self.fondo_paneles)
        self.ax.plot(sol.t, V, color='#0B3D6E', linewidth=2.0)
        self.ax.set_title("Estabilidad de Lyapunov", fontsize=10, fontweight='bold', color='#D32F2F')
        self.ax.set_xlabel("Tiempo (s)", fontsize=8)
        self.ax.set_ylabel("Energía V", fontsize=8)
        self.ax.grid(True, linestyle='--', alpha=0.6)
        
        self.canvas_grafica.draw()

    # --- Funciones de Lógica ---
   
if __name__ == "__main__":
    app = InterfazBRADA()
    app.mainloop()