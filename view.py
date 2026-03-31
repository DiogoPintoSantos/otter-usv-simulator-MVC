from PyQt6.QtWidgets import (QMainWindow, QWidget, QVBoxLayout, QFormLayout, QHBoxLayout,
                             QDoubleSpinBox, QSpinBox, QComboBox, QPushButton, QLabel, 
                             QGroupBox, QCheckBox) 
from PyQt6.QtCore import Qt, QFileInfo

from PyQt6.QtGui import QMovie

class OtterView(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("Painel de Controlo Otter USV - DINAV")
        self.resize(500, 850) # Aumentei um pouco a janela para caber tudo bem
        
        central_widget = QWidget()
        self.setCentralWidget(central_widget)
        main_layout = QVBoxLayout(central_widget)

        # ==================================================
        # ZONA 1: PARÂMETROS DO VEÍCULO (FÍSICA)
        # ==================================================
        self.veh_group = QGroupBox("Parâmetros do Veículo (Física)")
        veh_layout = QFormLayout()
        
        # Carga Útil
        self.mp_input = QDoubleSpinBox()
        self.mp_input.setRange(0.0, 45.0)
        self.mp_input.setValue(25.0)
        self.mp_input.setSuffix(" kg")
        veh_layout.addRow("Carga Útil (Payload):", self.mp_input)
        
        # Densidade da Água
        self.rho_input = QComboBox()
        self.rho_input.addItem("Água Salgada (1025 kg/m³)", 1025)
        self.rho_input.addItem("Água Doce (1000 kg/m³)", 1000)
        veh_layout.addRow("Tipo de Água:", self.rho_input)
        
        # Posição X da Carga Útil
        self.rpx_input = QDoubleSpinBox()
        self.rpx_input.setRange(-1.0, 1.0)
        self.rpx_input.setValue(0.05)
        self.rpx_input.setSuffix(" m")
        veh_layout.addRow("Posição X da Carga Útil (rp_x):", self.rpx_input)


        self.veh_group.setLayout(veh_layout)
        main_layout.addWidget(self.veh_group)

        # ==================================================
        # ZONA 2: PARÂMETROS DE CONTROLO (NAVEGAÇÃO)
        # ==================================================
        self.ctrl_group = QGroupBox("Parâmetros de Controlo (Navegação)")
        ctrl_layout = QFormLayout()
        self.mode_input = QComboBox()
        self.mode_input.addItems(['headingAutopilot', 'stepResponse'])
        ctrl_layout.addRow("Modo de Simulação:", self.mode_input)

        # Velocidade da Corrente
        self.vc_input = QDoubleSpinBox()
        self.vc_input.setRange(0.0, 5.0)
        self.vc_input.setValue(0.0)
        self.vc_input.setSuffix(" m/s")
        ctrl_layout.addRow("Vel. Corrente (V_c):", self.vc_input)

        # Direção da Corrente
        self.betac_input = QDoubleSpinBox()
        self.betac_input.setRange(-180.0, 180.0)
        self.betac_input.setValue(0.0)
        self.betac_input.setSuffix(" º")
        ctrl_layout.addRow("Dir. Corrente (beta_c):", self.betac_input)

        # Rumo Desejado
        self.ref_input = QDoubleSpinBox()
        self.ref_input.setRange(-180.0, 180.0)
        self.ref_input.setValue(0.0)
        self.ref_input.setSuffix(" º")
        ctrl_layout.addRow("Rumo Desejado (Piloto Auto):", self.ref_input)

        # Força de Avanço (tau_X)
        self.taux_input = QDoubleSpinBox()
        self.taux_input.setRange(0.0, 250.0)
        self.taux_input.setValue(120.0)
        self.taux_input.setSuffix(" N")
        ctrl_layout.addRow("Força de Avanço (Motores):", self.taux_input)

        # Frequência Natural do PID (Agressividade - wn)
        self.wn_input = QDoubleSpinBox()
        self.wn_input.setRange(0.1, 10.0)
        self.wn_input.setSingleStep(0.1)
        self.wn_input.setValue(2.5)
        self.wn_input.setSuffix(" rad/s")
        ctrl_layout.addRow("Agressividade do Piloto (wn):", self.wn_input)

        # Lógica do wn_d (Modelo de Referência)
        self.wnd_auto = QCheckBox("Automático (wn / 5)")
        self.wnd_auto.setChecked(True)
        self.wnd_input = QDoubleSpinBox()
        self.wnd_input.setRange(0.01, 2.0)
        self.wnd_input.setEnabled(False) #

        wnd_row = QHBoxLayout()
        wnd_row.addWidget(self.wnd_auto)
        wnd_row.addWidget(self.wnd_input)
        ctrl_layout.addRow("Freq. Modelo Ref (wn_d):", wnd_row)

        # Ligar a checkbox ao estado da caixa de texto
        self.wnd_auto.toggled.connect(lambda checked: self.wnd_input.setEnabled(not checked))

         # Frequência Natural do PID (rácio de amortecimento - zeta)
        self.zeta_input = QDoubleSpinBox()
        self.zeta_input.setRange(0.1, 1.5)
        self.zeta_input.setSingleStep(0.1)
        self.zeta_input.setValue(0.7)
        self.zeta_input.setSuffix(" ")
        ctrl_layout.addRow("Rácio de Amortecimento (zeta):", self.zeta_input)

        self.ctrl_group.setLayout(ctrl_layout)
        main_layout.addWidget(self.ctrl_group)
        
        # ==================================================
        # ZONA 2.25: Indicadores de Estabilidade (Tempo Real)
        # ==================================================


        middle_band_layout = QHBoxLayout() # O layout que vai segurar os dois lados

        # --- LADO ESQUERDO: Indicadores de Estabilidade ---
        self.ind_group = QGroupBox("Indicadores de Estabilidade (Tempo Real)")
        ind_layout = QFormLayout()

        self.lbl_m_total = QLabel("55.0 kg") 
        self.lbl_calado = QLabel("0.04 m")      
        self.lbl_trim = QLabel("0.00 kg.m")
        self.lbl_resposta = QLabel("Criticamente Amortecido") 
        self.lbl_status = QLabel("🟢 SEGURO")
        self.lbl_status.setStyleSheet("font-weight: bold; color: green;")

        ind_layout.addRow("Massa Total Est.:", self.lbl_m_total)
        ind_layout.addRow("Calado Estimado (T):", self.lbl_calado) 
        ind_layout.addRow("Momento de Trim:", self.lbl_trim)
        ind_layout.addRow("Resposta do PID:", self.lbl_resposta)   
        ind_layout.addRow("Estado do Casco:", self.lbl_status)
        
        self.ind_group.setLayout(ind_layout)
        middle_band_layout.addWidget(self.ind_group) # Adiciona à esquerda da faixa

        # --- LADO DIREITO: Botões de Ação ---
        self.action_group = QGroupBox("Comandos da Missão")
        action_layout = QVBoxLayout() # Botões empilhados na vertical

        self.btn_update = QPushButton("Atualizar Instância")
        self.btn_update.setStyleSheet("padding: 8px;")
        
        self.btn_simulate = QPushButton("▶ INICIAR SIMULAÇÃO")
        self.btn_simulate.setStyleSheet("background-color: #2E8B57; color: white; padding: 12px; font-size: 14px; font-weight: bold; border-radius: 5px;")
        
        self.btn_clear = QPushButton("⏹ FECHAR GRÁFICOS / LIMPAR")
        self.btn_clear.setStyleSheet("background-color: #CD5C5C; color: white; padding: 10px; font-weight: bold; border-radius: 5px;")

        action_layout.addWidget(self.btn_update)
        action_layout.addWidget(self.btn_simulate)
        action_layout.addWidget(self.btn_clear)
        action_layout.addStretch() # Empurra os botões para cima para ficarem alinhados

        self.action_group.setLayout(action_layout)
        middle_band_layout.addWidget(self.action_group) # Adiciona à direita da faixa

        # Por fim, adicionamos a faixa completa ao painel principal!
        main_layout.addLayout(middle_band_layout)


        # ==================================================
        # ZONA 2.5: Parâmetros de Simulação
        # ==================================================
        self.sim_group = QGroupBox("Simulation")
        sim_layout = QHBoxLayout() # Usamos Horizontal para ficar igual à tua imagem!

        # 1. Sample Time (QDoubleSpinBox - com 3 casas decimais)
        sim_layout.addWidget(QLabel("Sample time:"))
        self.sample_input = QDoubleSpinBox()
        self.sample_input.setDecimals(3)         # Permite ver o 0.020
        self.sample_input.setRange(0.001, 1.0)   # Passo mínimo de 1ms, máx de 1s
        self.sample_input.setSingleStep(0.01)
        self.sample_input.setValue(0.02)
        self.sample_input.setSuffix(" s")
        sim_layout.addWidget(self.sample_input)

        # 2. N Samples (QSpinBox puro - apenas inteiros)
        sim_layout.addWidget(QLabel("N samples:"))
        self.n_input = QSpinBox()
        self.n_input.setRange(100, 200000)       # Permite simular até 200 mil passos
        self.n_input.setSingleStep(1000)
        self.n_input.setValue(10000)
        sim_layout.addWidget(self.n_input)

        # 3. Sim Time Label (Texto dinâmico)
        self.sim_time_label = QLabel("Sim time: 200.0 s")
        self.sim_time_label.setStyleSheet("font-weight: bold;")
        sim_layout.addWidget(self.sim_time_label)

        self.sim_group.setLayout(sim_layout)
        main_layout.addWidget(self.sim_group)

        # 4. Ligar os eventos (Sempre que mudamos um valor, recalcula o tempo)
        self.sample_input.valueChanged.connect(self.update_sim_time)
        self.n_input.valueChanged.connect(self.update_sim_time)

        # ==================================================
        # ZONA 3: VISUALIZAÇÃO 3D DA SIMULAÇÃO (GIF)
        # ==================================================
        self.viz_group = QGroupBox("Visualização do Movimento do Otter USV")
        viz_layout = QVBoxLayout()
        
        # O QLabel que vai servir de ecrã para o GIF
        self.viz_canvas = QLabel("Simule para ver o movimento...")
        self.viz_canvas.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.viz_canvas.setMinimumSize(400, 400) # Dá espaço para o GIF crescer
        
        
        # O objeto Movie (O segredo!)
        self.movie = QMovie()
        self.viz_canvas.setMovie(self.movie)
        
        viz_layout.addWidget(self.viz_canvas)
        self.viz_group.setLayout(viz_layout)
        main_layout.addWidget(self.viz_group) # Dá mais espaço para a visualização crescer

       # ==================================================
        # BOTÕES E FEEDBACK
        # ==================================================
        """ self.btn_update = QPushButton("Atualizar Instanciação do Objeto")
        self.btn_update.setStyleSheet("padding: 8px; font-weight: bold;")
        main_layout.addWidget(self.btn_update)
        
        # NOVO: O Grande Botão de Simulação!
        self.btn_simulate = QPushButton("▶ INICIAR SIMULAÇÃO")
        self.btn_simulate.setStyleSheet("background-color: #2E8B57; color: white; padding: 12px; font-size: 14px; font-weight: bold; border-radius: 5px;")
        main_layout.addWidget(self.btn_simulate)

        self.btn_clear = QPushButton("⏹ FECHAR GRÁFICOS / LIMPAR")
        self.btn_clear.setStyleSheet("background-color: #CD5C5C; color: white; padding: 10px; font-weight: bold; border-radius: 5px;")
        main_layout.addWidget(self.btn_clear)"""

        self.status_label = QLabel("Sistema Pronto a Iniciar...")
        self.status_label.setAlignment(Qt.AlignmentFlag.AlignCenter)
        main_layout.addWidget(self.status_label) 

    # ==========================================
    # MÉTODOS DE ACESSO PARA O CONTROLLER
    # ==========================================
    def get_mp_value(self):
        return self.mp_input.value()

    def get_rho_value(self):
        return self.rho_input.currentData()
    
    def get_vc_value(self):
        return self.vc_input.value()
    
    def get_betac_value(self):
        return self.betac_input.value()
    
    def get_ref_value(self):
        return self.ref_input.value()

    def get_taux_value(self):
        return self.taux_input.value()

    def get_wn_value(self):
        return self.wn_input.value()
    
    def get_zeta_value(self):
        return self.zeta_input.value()

    def get_rpx_value(self):
        return self.rpx_input.value()
    
    def update_sim_time(self):
        """Calcula o tempo total de simulação em tempo real na interface."""
        total_time = self.sample_input.value() * self.n_input.value()
        self.sim_time_label.setText(f"Sim time: {total_time:.1f} s")

    def get_sample_time(self):
        return self.sample_input.value()

    def get_n_samples(self):
        return self.n_input.value()
    # ==========================================
    # MÉTODOS DE ATUALIZAÇÃO VISUAL (OBSERVER)
    # ==========================================
    def update_mass_display(self, nova_massa):
        self.status_label.setText(f"Física Atualizada! Massa Total: {nova_massa} kg")
        self.status_label.setStyleSheet("color: blue; font-weight: bold;")

    def show_status(self, message, is_error=False):
        if is_error:
            self.status_label.setStyleSheet("color: red; font-weight: bold;")
        else:
            self.status_label.setStyleSheet("color: green; font-weight: bold;")
        self.status_label.setText(message)

    def update_3d_visualization(self, gif_filename='3D_animation.gif'):
        """Carrega e arranca o GIF de animação 3D na interface."""
        file_info = QFileInfo(gif_filename)
        if not file_info.exists():
            self.show_status("Erro: O ficheiro de animação GIF não foi encontrado.", is_error=True)
            self.viz_canvas.setText("Animação não encontrada.")
            return

        # Para o filme atual, carrega o novo ficheiro e arranca!
        self.movie.stop()
        self.movie.setFileName(gif_filename)
        self.movie.start()
        print(f"[View] Animação carregada de {gif_filename}")
    