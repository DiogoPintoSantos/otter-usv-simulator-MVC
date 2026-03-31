#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
otter.py: 
    Class for the Maritime Robotics Otter USV, www.maritimerobotics.com. 
    The length of the USV is L = 2.0 m. The constructors are:

    otter()                                          
        Step inputs for propeller revolutions n1 and n2
        
    otter('headingAutopilot',psi_d,V_current,beta_current,tau_X)  
       Heading autopilot with options:
          psi_d: desired yaw angle (deg)
          V_current: current speed (m/s)
          beta_c: current direction (deg)
          tau_X: surge force, pilot input (N)
        
Methods:
    
[nu,u_actual] = dynamics(eta,nu,u_actual,u_control,sampleTime) returns 
    nu[k+1] and u_actual[k+1] using Euler's method. The control inputs are:

    u_control = [ n1 n2 ]' where 
        n1: propeller shaft speed, left (rad/s)
        n2: propeller shaft speed, right (rad/s)

u = headingAutopilot(eta,nu,sampleTime) 
    PID controller for automatic heading control based on pole placement.

u = stepInput(t) generates propeller step inputs.

[n1, n2] = controlAllocation(tau_X, tau_N)     
    Control allocation algorithm.
    
References: 
  T. I. Fossen (2021). Handbook of Marine Craft Hydrodynamics and Motion 
     Control. 2nd. Edition, Wiley. 
     URL: www.fossen.biz/wiley            

Author:     Thor I. Fossen
"""
import numpy as np
import math
from python_vehicle_simulator.lib.control import PIDpolePlacement
from python_vehicle_simulator.lib.gnc import Smtrx, Hmtrx, Rzyx, m2c, crossFlowDrag, sat
from PyQt6.QtCore import QObject, pyqtSignal
# Class Vehicle
class otter(QObject):
    physics_updated = pyqtSignal(float)  # Sinal para notificar a View sobre atualizações na física
    """
    otter()                                           Propeller step inputs
    otter('headingAutopilot',psi_d,V_c,beta_c,tau_X)  Heading autopilot
    
    Inputs:
        psi_d: desired heading angle (deg)
        V_c: current speed (m/s)
        beta_c: current direction (deg)
        tau_X: surge force, pilot input (N)        
    """

    def __init__(
        self, 
        controlSystem="stepInput", 
        r = 0, 
        V_current = 0, 
        beta_current = 0,
        tau_X = 120
    ):
        super().__init__()  # Inicializa a classe base QObject para sinais e slots
        # Constants
        D2R = math.pi / 180     # deg2rad
        self.g = 9.81           # acceleration of gravity (m/s^2)
        rho = 1025              # density of water (kg/m^3)

        if controlSystem == "headingAutopilot":
            self.controlDescription = (
                "Heading autopilot, psi_d = "
                + str(r)
                + " deg"
                )
        else:
            self.controlDescription = "Step inputs for n1 and n2"
            controlSystem = "stepInput"

        self._ref = r
        self._V_c = V_current
        self._beta_c = beta_current * D2R
        self.controlMode = controlSystem
        self._tauX = tau_X  # surge force (N)

        # Initialize the Otter USV model
        self.T_n = 0.1  # propeller time constants (s)
        self.L = 2.0    # length (m)
        self.B = 1.08   # beam (m)
        self.nu = np.array([0, 0, 0, 0, 0, 0], float)  # velocity vector
        self.u_actual = np.array([0, 0], float)  # propeller revolution states
        self.name = "Otter USV (see 'otter.py' for more details)"

        self.controls = [
            "Left propeller shaft speed (rad/s)",
            "Right propeller shaft speed (rad/s)"
        ]
        self.dimU = len(self.controls)

        # Vehicle parameters (Transformados em Privados para o MVC)
        self._m = 55.0         # Massa do casco (kg)
        self._mp = 25.0        # Payload (kg)
        self._rho = 1025       # Densidade da água (kg/m^3) - 1025 Salgada, 1000 Doce
        self._rp_x = 0.05     # Posição X da carga útil (m)
        # -------------------------------------------------------------------
        # MAGIA DO MVC: Chamamos a função que calcula a física toda
        # -------------------------------------------------------------------
        self._update_matrices()

        # Heading autopilot (Mantém-se igual)
        self.e_int = 0  
        self._wn = 2.5   
        self._zeta = 1

        # Posição X da carga útil (NOVO - O barco tem 2 metros, logo vai de -1 a 1)
        self._rp_x = 0.05

        # Reference model (Mantém-se igual)
        self.r_max = 10 * math.pi / 180  
        self.psi_d = 0   
        self.r_d = 0
        self.a_d = 0
        self.wn_d = 0.5  
        self.zeta_d = 1
    
    # ==========================================
    # GETTERS E SETTERS (MVC - MODEL)
    # ==========================================
    
    @property
    def mp(self):
        return self._mp

    @mp.setter
    def mp(self, value):
        if value < 0:
            raise ValueError("Erro Físico: A carga útil não pode ser negativa!")
        if value > 45.0:
            raise ValueError("Erro Físico: Risco de afundamento. Carga excede 45 kg.")
        self._mp = float(value)
        self._update_matrices() # Recalcula a hidrodinâmica

    @property
    def rho(self):
        return self._rho

    @rho.setter
    def rho(self, value):
        if value < 990 or value > 1030:
            raise ValueError("Erro: Densidade irrealista. Use 1000 (Doce) ou 1025 (Salgada).")
        self._rho = float(value)
        self._update_matrices() # Recalcula a hidrodinâmica

    @property
    def V_c(self):
        return self._V_c

    @V_c.setter
    def V_c(self, value):
        if value < 0:
            raise ValueError("Erro Físico: A velocidade da corrente não pode ser negativa!")
        if value > 5.0:
                raise ValueError("Aviso:Velocidade da corrente superior a 5 m/s,  é irrealista para este USV.")
        self._V_c = float(value)

    @property
    def beta_c(self):
        return self._beta_c * (180 / math.pi)  # Retorna em graus para a View
    
    @beta_c.setter
    def beta_c(self, value):
        if value < -180 or value > 180:
            raise ValueError("Erro: Direção da corrente deve estar entre -180 e 180 graus.")
        self._beta_c = float(value) * (math.pi / 180)  # Armazena em radianos para os cálculos

    @property
    def ref(self):
        return self._ref
    
    @ref.setter
    def ref(self, value):
        if value < -180 or value > 180:
            raise ValueError("Erro: Rumo desejado deve estar entre -180 e 180 graus.")
        self._ref = float(value)

    @property
    def tauX(self):
        return self._tauX
    
    @tauX.setter
    def tauX(self, value):
        if value < 0:
            raise ValueError("Erro: A força de surge (tauX) não pode ser negativa.")
        if value > 250:
            raise ValueError("Aviso: Força excede a capacidade dos motores do Otter.")
        self._tauX = float(value)

    @property
    def wn(self):
        return self._wn
    
    @wn.setter
    def wn(self, value):
        if value <= 0:
            raise ValueError("Erro: A agressividade do PID (wn) tem de ser maior que zero.")
        self._wn = float(value)

    @property
    def rp_x(self):
        return self._rp_x
    
    @rp_x.setter
    def rp_x(self, value):
        if value < -1.0 or value > 1.0:
            raise ValueError("Erro:A carga tem de estar dentro dos limites do barco (-1 a 1 m).")
        self._rp_x = float(value)
        self._update_matrices() # Recalcula a hidrodinâmica com a nova

    @property
    def zeta(self):
        return self._zeta
    
    @zeta.setter
    def zeta(self, value):
        if value <= 0.2:
            raise ValueError("Erro: O amortecimento (zeta) tem de ser positivo.")
        if value > 1.5:
            raise ValueError("Aviso: Amortecimento (zeta) acima de 1.5 é irrealista para este tipo de controle.")
        self._zeta = float(value)


    @property
    def m_total(self):
        """Getter dinâmico para a massa total."""
        return self._m + self._mp

    # ==========================================
    # CÁLCULOS HIDRODINÂMICOS (ATUALIZAÇÃO)
    # ==========================================
    def _update_matrices(self):
        """Recalcula todas as matrizes físicas do veículo se os parâmetros mudarem."""
        self.rp = np.array([self._rp_x, 0, -0.35], float) 
        rg_hull = np.array([0.2, 0, -0.2], float)    
        
        # CG corrigido dinamicamente com a carga útil
        rg = (self._m * rg_hull + self._mp * self.rp) / self.m_total  
        self.S_rg = Smtrx(rg)
        self.H_rg = Hmtrx(rg)
        self.S_rp = Smtrx(self.rp)

        R44 = 0.4 * self.B  
        R55 = 0.25 * self.L
        R66 = 0.25 * self.L
        T_sway = 1.0        
        T_yaw = 1.0         
        Umax = 6 * 0.5144   

        self.B_pont = 0.25  
        y_pont = 0.395      
        Cw_pont = 0.75      
        Cb_pont = 0.4       

        # Volume e Calado (agora dependem do self._rho e self.m_total dinâmicos)
        nabla = self.m_total / self._rho  
        self.T = nabla / (2 * Cb_pont * self.B_pont * self.L)  
        
        Ig_CG = self._m * np.diag(np.array([R44 ** 2, R55 ** 2, R66 ** 2]))
        self.Ig = Ig_CG - self._m * self.S_rg @ self.S_rg - self._mp * self.S_rp @ self.S_rp

        self.l1 = -y_pont  
        self.l2 = y_pont  
        self.k_pos = 0.02216 / 2  
        self.k_neg = 0.01289 / 2  
        self.n_max = math.sqrt((0.5 * 24.4 * self.g) / self.k_pos)  
        self.n_min = -math.sqrt((0.5 * 13.6 * self.g) / self.k_neg) 

        MRB_CG = np.zeros((6, 6))
        MRB_CG[0:3, 0:3] = self.m_total * np.identity(3)
        MRB_CG[3:6, 3:6] = self.Ig
        MRB = self.H_rg.T @ MRB_CG @ self.H_rg

        Xudot = -0.1 * self._m
        Yvdot = -1.5 * self._m
        Zwdot = -1.0 * self._m
        Kpdot = -0.2 * self.Ig[0, 0]
        Mqdot = -0.8 * self.Ig[1, 1]
        Nrdot = -1.7 * self.Ig[2, 2]

        self.MA = -np.diag([Xudot, Yvdot, Zwdot, Kpdot, Mqdot, Nrdot])

        self.M = MRB + self.MA
        self.Minv = np.linalg.inv(self.M)

        Aw_pont = Cw_pont * self.L * self.B_pont  
        I_T = (2 * (1 / 12) * self.L * self.B_pont ** 3 * (6 * Cw_pont ** 3 / ((1 + Cw_pont) * (1 + 2 * Cw_pont))) + 2 * Aw_pont * y_pont ** 2)
        I_L = 0.8 * 2 * (1 / 12) * self.B_pont * self.L ** 3
        KB = (1 / 3) * (5 * self.T / 2 - 0.5 * nabla / (self.L * self.B_pont))
        BM_T = I_T / nabla  
        BM_L = I_L / nabla
        KM_T = KB + BM_T    
        KM_L = KB + BM_L
        KG = self.T - rg[2]
        GM_T = KM_T - KG    
        GM_L = KM_L - KG

        G33 = self._rho * self.g * (2 * Aw_pont)  
        G44 = self._rho * self.g * nabla * GM_T
        G55 = self._rho * self.g * nabla * GM_L
        G_CF = np.diag([0, 0, G33, G44, G55, 0])  
        LCF = -0.2
        H = Hmtrx(np.array([LCF, 0.0, 0.0]))  
        self.G = H.T @ G_CF @ H

        w3 = math.sqrt(G33 / self.M[2, 2])
        w4 = math.sqrt(G44 / self.M[3, 3])
        w5 = math.sqrt(G55 / self.M[4, 4])

        Xu = -24.4 * self.g / Umax  
        Yv = -self.M[1, 1] / T_sway 
        Zw = -2 * 0.3 * w3 * self.M[2, 2]  
        Kp = -2 * 0.2 * w4 * self.M[3, 3]
        Mq = -2 * 0.4 * w5 * self.M[4, 4]
        Nr = -self.M[5, 5] / T_yaw  

        self.D = -np.diag([Xu, Yv, Zw, Kp, Mq, Nr])

        B = self.k_pos * np.array([[1, 1], [-self.l1, -self.l2]])
        self.Binv = np.linalg.inv(B)
        self.physics_updated.emit(self.m_total) # Avisa o Controller/View que a massa mudou

    def dynamics(self, eta, nu, u_actual, u_control, sampleTime):
        """
        [nu,u_actual] = dynamics(eta,nu,u_actual,u_control,sampleTime) integrates
        the Otter USV equations of motion using Euler's method.
        """

        # Input vector
        n = np.array([u_actual[0], u_actual[1]])

        # Current velocities
        u_c = self.V_c * math.cos(self.beta_c - eta[5])  # current surge vel.
        v_c = self.V_c * math.sin(self.beta_c - eta[5])  # current sway vel.

        nu_c = np.array([u_c, v_c, 0, 0, 0, 0], float)  # current velocity vector
        Dnu_c = np.array([nu[5]*v_c, -nu[5]*u_c, 0, 0, 0, 0],float) # derivative
        nu_r = nu - nu_c  # relative velocity vector

        # Rigid body and added mass Coriolis and centripetal matrices
        # CRB_CG = [ (m+mp) * Smtrx(nu2)          O3   (Fossen 2021, Chapter 6)
        #              O3                   -Smtrx(Ig*nu2)  ]
        CRB_CG = np.zeros((6, 6))
        CRB_CG[0:3, 0:3] = self.m_total * Smtrx(nu[3:6])
        CRB_CG[3:6, 3:6] = -Smtrx(np.matmul(self.Ig, nu[3:6]))
        CRB = self.H_rg.T @ CRB_CG @ self.H_rg  # transform CRB from CG to CO

        CA = m2c(self.MA, nu_r)
        # Uncomment to cancel the Munk moment in yaw, if stability problems
        # CA[5, 0] = 0  
        # CA[5, 1] = 0 
        # CA[0, 5] = 0
        # CA[1, 5] = 0

        C = CRB + CA

        # Payload force and moment expressed in BODY
        R = Rzyx(eta[3], eta[4], eta[5])
        f_payload = np.matmul(R.T, np.array([0, 0, self.mp * self.g], float))              
        m_payload = np.matmul(self.S_rp, f_payload)
        g_0 = np.array([ f_payload[0],f_payload[1],f_payload[2], 
                         m_payload[0],m_payload[1],m_payload[2] ])

        # Control forces and moments - with propeller revolution saturation
        thrust = np.zeros(2)
        for i in range(0, 2):

            n[i] = sat(n[i], self.n_min, self.n_max)  # saturation, physical limits

            if n[i] > 0:  # positive thrust
                thrust[i] = self.k_pos * n[i] * abs(n[i])
            else:  # negative thrust
                thrust[i] = self.k_neg * n[i] * abs(n[i])

        # Control forces and moments
        tau = np.array(
            [
                thrust[0] + thrust[1],
                0,
                0,
                0,
                0,
                -self.l1 * thrust[0] - self.l2 * thrust[1],
            ]
        )

        # Hydrodynamic linear damping + nonlinear yaw damping
        tau_damp = -np.matmul(self.D, nu_r)
        tau_damp[5] = tau_damp[5] - 10 * self.D[5, 5] * abs(nu_r[5]) * nu_r[5]

        # State derivatives (with dimension)
        tau_crossflow = crossFlowDrag(self.L, self.B_pont, self.T, nu_r)
        sum_tau = (
            tau
            + tau_damp
            + tau_crossflow
            - np.matmul(C, nu_r)
            - np.matmul(self.G, eta)
            + g_0
        )

        nu_dot = Dnu_c + np.matmul(self.Minv, sum_tau)  # USV dynamics
        n_dot = (u_control - n) / self.T_n  # propeller dynamics

        # Forward Euler integration [k+1]
        nu = nu + sampleTime * nu_dot
        n = n + sampleTime * n_dot

        u_actual = np.array(n, float)

        return nu, u_actual


    def controlAllocation(self, tau_X, tau_N):
        """
        [n1, n2] = controlAllocation(tau_X, tau_N)
        """
        tau = np.array([tau_X, tau_N])  # tau = B * u_alloc
        u_alloc = np.matmul(self.Binv, tau)  # u_alloc = inv(B) * tau

        # u_alloc = abs(n) * n --> n = sign(u_alloc) * sqrt(u_alloc)
        n1 = np.sign(u_alloc[0]) * math.sqrt(abs(u_alloc[0]))
        n2 = np.sign(u_alloc[1]) * math.sqrt(abs(u_alloc[1]))

        return n1, n2


    def headingAutopilot(self, eta, nu, sampleTime):
        """
        u = headingAutopilot(eta,nu,sampleTime) is a PID controller
        for automatic heading control based on pole placement.

        tau_N = (T/K) * a_d + (1/K) * rd
               - Kp * ( ssa( psi-psi_d ) + Td * (r - r_d) + (1/Ti) * z )

        """
        psi = eta[5]  # yaw angle
        r = nu[5]  # yaw rate
        e_psi = psi - self.psi_d  # yaw angle tracking error
        e_r = r - self.r_d  # yaw rate tracking error
        psi_ref = self.ref * math.pi / 180  # yaw angle setpoint

        wn = self.wn  # PID natural frequency
        zeta = self.zeta  # PID natural relative damping factor
        wn_d = self.wn_d  # reference model natural frequency
        zeta_d = self.zeta_d  # reference model relative damping factor

        m = 41.4  # moment of inertia in yaw including added mass
        T = 1
        K = T / m
        d = 1 / K
        k = 0

        # PID feedback controller with 3rd-order reference model
        tau_X = self.tauX

        [tau_N, self.e_int, self.psi_d, self.r_d, self.a_d] = PIDpolePlacement(
            self.e_int,
            e_psi,
            e_r,
            self.psi_d,
            self.r_d,
            self.a_d,
            m,
            d,
            k,
            wn_d,
            zeta_d,
            wn,
            zeta,
            psi_ref,
            self.r_max,
            sampleTime,
        )

        [n1, n2] = self.controlAllocation(tau_X, tau_N)
        u_control = np.array([n1, n2], float)

        return u_control


    def stepInput(self, t):
        """
        u = stepInput(t) generates propeller step inputs.
        """
        n1 = 100  # rad/s
        n2 = 80

        if t > 30 and t < 100:
            n1 = 80
            n2 = 120
        else:
            n1 = 0
            n2 = 0

        u_control = np.array([n1, n2], float)

        return u_control
