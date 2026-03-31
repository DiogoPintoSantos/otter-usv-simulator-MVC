import sys
import os 

pasta_atual = os.path.dirname(os.path.abspath(__file__))
sys.path.append(os.path.abspath(os.path.join(pasta_atual, '..')))
sys.path.append(os.path.abspath(os.path.join(pasta_atual, '../..')))

from PyQt6.QtWidgets import QApplication
from otter import otter          # Importa o nosso Model (O Cérebro)
from view import OtterView       # Importa a nossa View (A Interface)
# IMPORTS: Para os gráficos e o motor do Fossen
import matplotlib.pyplot as plt
import numpy as np
from lib import simulate, plotVehicleStates, plotControls, plot3D

class OtterController:
    def __init__(self):
        # 1. Instancia o Modelo e a View
        self.model = otter('headingAutopilot')
        self.view = OtterView()

        # 2. Liga os botões da interface às funções do Controller
        self._bind_signals()

        # 3. Sincroniza a View com os valores iniciais do Model
        self.view.mp_input.setValue(self.model.mp)
        
        # Define o dropdown consoante a densidade inicial (Doce=1000, Salgada=1025)
        index = self.view.rho_input.findData(self.model.rho)
        if index != -1:
            self.view.rho_input.setCurrentIndex(index)
        self.model.physics_updated.connect(self.view.update_mass_display)

    def _bind_signals(self):
        """Fica à escuta do clique no botão 'Atualizar Matrizes Físicas'."""
        self.view.btn_update.clicked.connect(self.update_physics)
        self.view.btn_simulate.clicked.connect(self.run_simulation)
        self.view.btn_clear.clicked.connect(self.limpar_tudo)
        # Monitorizar mudanças na Física
        self.view.mp_input.valueChanged.connect(self.atualizar_indicadores_visuais)
        self.view.rpx_input.valueChanged.connect(self.atualizar_indicadores_visuais)
        self.view.rho_input.currentIndexChanged.connect(self.atualizar_indicadores_visuais)
        # Monitorizar mudanças no Controlo
        self.view.wn_input.valueChanged.connect(self.atualizar_indicadores_visuais)
        self.view.zeta_input.valueChanged.connect(self.atualizar_indicadores_visuais)
        self.view.wnd_auto.toggled.connect(self.atualizar_indicadores_visuais)
        self.view.mode_input.currentTextChanged.connect(self.atualizar_modo_controlo)

    def update_physics(self):
        """Lê os dados da View e tenta injetá-los no Model."""
        # 1. Lemos os parâmetros da Zona 1 (Física)
        novo_mp = self.view.get_mp_value()
        novo_rho = self.view.get_rho_value()
        novo_rpx = self.view.get_rpx_value()
        # 2. Lemos os parâmetros da Zona 2 (Controlo) - NOMES CORRIGIDOS!
        novo_vc = self.view.get_vc_value()
        novo_betac = self.view.get_betac_value()
        novo_ref = self.view.get_ref_value()
        novo_taux = self.view.get_taux_value()
        novo_wn = self.view.get_wn_value()  
        novo_zeta = self.view.get_zeta_value()

        # ===================================================================
        # ESCUDO 1: O ESCUDO FÍSICO (MOMENTO DE TRIM)
        # ===================================================================

        # 1. Escudo de Trim (Risco de Afocinhar/Capotar)
        momento_trim = novo_mp * abs(novo_rpx)
        if momento_trim > 15.0:
            self.view.show_status(f"Bloqueado: Momento de Trim ({momento_trim:.1f}) extremo. Mova a carga para o centro.", is_error=True)
            return False

        # 2. Escudo de Derrapagem (Velocidade vs. Agressividade de Curva)
        fator_curva = novo_taux * novo_wn
        if fator_curva > 400.0:
            self.view.show_status("Bloqueado: Alta velocidade com curva agressiva causa capotamento. Reduza a Força ou o 'wn'.", is_error=True)
            return False 

        # 3. Escudo de Ressonância (Mola muito forte, pouco amortecedor)
        if novo_zeta > 0: # Evitar divisão por zero
            fator_ressonancia = novo_wn / novo_zeta
            if fator_ressonancia > 12.0:
                self.view.show_status("Bloqueado: Ressonância! O barco vai vibrar até quebrar. Aumente o 'zeta' ou baixe o 'wn'.", is_error=True)
                return False

        # 4. Escudo do Chicote (Tentar virar 180º num milissegundo)
        fator_chicote = abs(novo_ref) * novo_wn
        if fator_chicote > 400.0: # Exemplo: 180 graus * 2.5 wn = 450 (Bloqueia)
            self.view.show_status(f"Bloqueado: Curva inicial muito brusca para esta agressividade. Baixe o 'wn'.", is_error=True)
            return False
            
        # 5. Escudo Ambiental (Limitar Tsunami)
        if novo_vc > 2.5:
            self.view.show_status(f"Bloqueado: Correnteza de {novo_vc}m/s excede limites físicos do Otter. Máx seguro: 2.5m/s", is_error=True)
            return False

        try:
            # Tenta injetar no Model (aciona as validações de segurança dos @setters)
            self.model.mp = novo_mp
            self.model.rho = novo_rho
            self.model.V_c = novo_vc
            self.model.beta_c = novo_betac
            self.model.ref = novo_ref
            self.model.rp_x = novo_rpx
            self.model.tauX = novo_taux
            self.model.wn = novo_wn
            self.model.zeta = novo_zeta
            # Mensagem de sucesso na View
            mensagem = (f"Física Atualizada! | Massa: {self.model.m_total} kg no CG_x: {self.model.rp_x}m\n"
                        f"Corrente: {self.model.V_c} m/s | Rumo: {self.model.ref}º | Avanço: {self.model.tauX}N | Agressividade: {self.model.wn} rad/s")
            self.view.show_status(mensagem, is_error=False)
            return True
        
            print(f"[Controller] Atualizado com sucesso: mp={self.model.mp}, rp_x={self.model.rp_x}, tauX={self.model.tauX}, wn={self.model.wn}")

        except ValueError as erro:
            # Se a validação física falhar, mostra o erro a vermelho
            self.view.show_status(str(erro), is_error=True)
            print(f"[Controller] Bloqueado pelo Model: {erro}")
            return False   


    def run_simulation(self):
        """Atira o barco para a água e corre a matemática do Fossen."""
        plt.ion()
        plt.close('all')  # Fecha gráficos anteriores para evitar confusão

        "self.view.movie.stop()"

        modo_escolhido = self.view.mode_input.currentText()
        self.model = otter(modo_escolhido) 

        # 2. Configura o wn_d (Lógica Automática vs Manual)
        if self.view.wnd_auto.isChecked():
            wn = self.view.get_wn_value()
            self.model.wn_d = wn / 5.0 # Regra de ouro da engenharia
        else:
            self.model.wn_d = self.view.wnd_input.value()
       
        self.model.physics_updated.connect(self.view.update_mass_display)
        # 1. Garante que as matrizes estão atualizadas com o que está no ecrã
        if self.update_physics() == False:
            print("[Simulação Abortada] Parâmetros inseguros.")
            return # Sai da função imediatamente, não corre o Fossen!

        # 2. Dá feedback visual para o utilizador não achar que o programa crashou
        self.view.show_status("A simular 10.000 iterações... Por favor aguarde.", is_error=False)
        self.view.status_label.setStyleSheet("color: #FFA500; font-weight: bold;") # Fica laranja
        QApplication.processEvents() # Força a janela a atualizar o texto ANTES de bloquear a pensar!

      

        try:

            N = self.view.get_n_samples()
            sampleTime = self.view.get_sample_time()

            # 4. CORRE O MOTOR DO FOSSEN! (Passamos o nosso barco inteligente como argumento)
            [simTime, simData] = simulate(N, sampleTime, self.model)

            if np.isnan(simData).any() or np.isinf(simData).any():
                raise ValueError("Explosão Física! Os valores geraram instabilidade matemática infinita.")

            # 5. Gera os gráficos fantásticos
            plotVehicleStates(simTime, simData, 1)
            plotControls(simTime, simData, self.model, 2)
            plot3D(simData, 50, 10, '3D_animation.gif', 3)

            self.gerar_relatorio_avancado(simTime, simData)
            
            # 6. Avisa o utilizador e mostra os gráficos
            self.view.show_status("Simulação Concluída! Fecha os gráficos para continuar.", is_error=False)
            
            # O plt.show() vai pausar a interface do barco até tu fechares as janelas dos gráficos
            plt.show() 
            
            # Quando fechares os gráficos, ele volta a ficar verde e pronto
            self.view.show_status("Pronto para nova simulação.", is_error=False)

        except Exception as erro:
            self.view.show_status(f"Erro ao correr simulação: {erro}", is_error=True)
            print(f"[Erro de Simulação]: {erro}")

        else:
            # NOVO: Se o Fossen gerou o GIF com sucesso, mandamos a View mostrá-lo!
            # (Chamamos no finally para tentar carregar mesmo que o plot dê erro)
            self.view.update_3d_visualization('3D_animation.gif')

    def gerar_relatorio_avancado(self, simTime, simData):
        """Gera um gráfico 2D da trajetória com interatividade Hover (Rato)."""
        import numpy as np
        import math
        import matplotlib.pyplot as plt

        # ==========================================================
        # O SEGREDO DO ERRO: Achatar (flatten) os dados!
        # Garante que as matrizes do Fossen viram listas de números puros
        # ==========================================================
        simTime_flat = np.asarray(simTime).flatten()
        x_norte = np.asarray(simData[:, 0]).flatten()
        y_este  = np.asarray(simData[:, 1]).flatten()
        psi     = np.asarray(simData[:, 5]).flatten() * (180 / math.pi)
        u       = np.asarray(simData[:, 6]).flatten()
        v       = np.asarray(simData[:, 7]).flatten()
        velocidade_total = np.sqrt(u**2 + v**2)

        # Criar a nova janela e eixos
        fig, ax = plt.subplots(figsize=(10, 8))
        fig.canvas.manager.set_window_title("Relatório de Missão DINAV - Interativo")

        # Desenhar as linhas
        linha, = ax.plot(y_este, x_norte, 'b-', linewidth=2, label='Trajetória do Otter')
        ax.plot(y_este[0], x_norte[0], 'g*', markersize=12, label='Partida')
        ax.plot(y_este[-1], x_norte[-1], 'rs', markersize=8, label='Chegada')

        # A MAGIA DO HOVER: Configurar o balão invisível
        annot = ax.annotate("", xy=(0,0), xytext=(15,15),
                            textcoords="offset points",
                            bbox=dict(boxstyle="round4,pad=0.5", fc="lightyellow", ec="black", lw=1),
                            arrowprops=dict(arrowstyle="->", connectionstyle="arc3,rad=0.1"))
        annot.set_visible(False)

        def update_annot(ind):
            # Garantir que o índice é um número inteiro (e não um array)
            idx = int(ind["ind"][0]) 
            pos_x, pos_y = linha.get_data()
            annot.xy = (pos_x[idx], pos_y[idx])

            # Textos formatados
            texto = (f"Tempo: {simTime_flat[idx]:.1f} s\n"
                     f"Velocidade: {velocidade_total[idx]:.2f} m/s\n"
                     f"Rumo (Psi): {psi[idx]:.1f}º\n"
                     f"Posição: N={x_norte[idx]:.1f}, E={y_este[idx]:.1f}")
            annot.set_text(texto)
            annot.get_bbox_patch().set_alpha(0.9)

        def hover(event):
            vis = annot.get_visible()
            if event.inaxes == ax:
                cont, ind = linha.contains(event)
                if cont:
                    update_annot(ind)
                    annot.set_visible(True)
                    fig.canvas.draw_idle() # Atualiza o gráfico
                else:
                    if vis:
                        annot.set_visible(False)
                        fig.canvas.draw_idle()

        # Ligar o rato à função
        fig.canvas.mpl_connect("motion_notify_event", hover)

        # Estética final
        ax.set_title('Avaliação Interativa GNC - Passe o rato na linha azul!', fontsize=14, fontweight='bold')
        ax.set_xlabel('Posição Este / East (m)')
        ax.set_ylabel('Posição Norte / North (m)')
        ax.grid(True, linestyle='--', alpha=0.7)
        ax.legend()
        ax.axis('equal')


    def limpar_tudo(self):
        """Fecha todos os gráficos abertos e limpa a animação 3D."""
        import matplotlib.pyplot as plt
        
        # 1. Fecha todas as janelas do Matplotlib à força!
        plt.close('all')
        
        # 2. Pára o filme do GIF e limpa o ecrã
        self.view.movie.stop()
        self.view.viz_canvas.clear()
        
        # 3. Repõe o texto padrão
        self.view.viz_canvas.setText("Simule para ver o movimento...")
        self.view.show_status("Simulação limpa. Sistema pronto para novos parâmetros.", is_error=False)
        print("[Controller] Gráficos fechados e ecrã limpo.")

    def atualizar_indicadores_visuais(self):
        """Calcula a estabilidade, física e controlo em tempo real para a UI."""
        # 1. Obter valores atuais
        mp = self.view.get_mp_value()
        rpx = self.view.get_rpx_value()
        rho = self.view.get_rho_value()  # Traz 1025 ou 1000
        wn = self.view.get_wn_value()
        zeta = self.view.get_zeta_value()
        
        # --- A. CÁLCULOS FÍSICOS (Arquimedes e Trim) ---
        m_total = 55.0 + mp
        momento = mp * abs(rpx)
        
        # Princípio de Arquimedes: Volume = Massa / Densidade
        # Área estimada de flutuação dos pontões do Otter = ~1.5 m^2
        calado_estimado = (m_total / rho) / 1.5 
        
        self.view.lbl_m_total.setText(f"{m_total:.1f} kg")
        self.view.lbl_trim.setText(f"{momento:.2f} kg.m")
        self.view.lbl_calado.setText(f"{calado_estimado:.3f} m")

        # Semáforo de Segurança Física
        if momento > 15.0 or mp > 45.0:
            self.view.lbl_status.setText("🔴 CRÍTICO / CAPOTAMENTO")
            self.view.lbl_status.setStyleSheet("font-weight: bold; color: red;")
        elif momento > 10.0 or calado_estimado > 0.08:
            self.view.lbl_status.setText("🟡 ALERTA: PROA PESADA")
            self.view.lbl_status.setStyleSheet("font-weight: bold; color: orange;")
        else:
            self.view.lbl_status.setText("🟢 SEGURO")
            self.view.lbl_status.setStyleSheet("font-weight: bold; color: green;")

        # --- B. TEORIA DE CONTROLO (PID e Auto wn_d) ---
        
        # Classificação do Amortecimento
        if zeta < 1.0:
            self.view.lbl_resposta.setText("Subamortecido (Oscilatório)")
            self.view.lbl_resposta.setStyleSheet("color: orange;")
        elif zeta == 1.0:
            self.view.lbl_resposta.setText("Criticamente Amortecido")
            self.view.lbl_resposta.setStyleSheet("color: green;")
        else:
            self.view.lbl_resposta.setText("Sobreamortecido (Lento)")
            self.view.lbl_resposta.setStyleSheet("color: lightblue;")

        # Atualiza visualmente a caixa do wn_d se o "Auto" estiver ligado
        if hasattr(self.view, 'wnd_auto') and self.view.wnd_auto.isChecked():
            self.view.wnd_input.setValue(wn / 5.0)

    def atualizar_modo_controlo(self):
        """Ativa/Desativa caixas da UI dependendo do modo escolhido."""
        modo = self.view.mode_input.currentText()
        
        if modo == 'headingAutopilot':
            # Liga o cérebro do piloto
            self.view.ref_input.setEnabled(True)
            self.view.wn_input.setEnabled(True)
            self.view.zeta_input.setEnabled(True)
            self.view.wnd_auto.setEnabled(True)
            self.view.wnd_input.setEnabled(not self.view.wnd_auto.isChecked())
        else:
            # Desliga o cérebro do piloto (Step Response)
            self.view.ref_input.setEnabled(False)
            self.view.wn_input.setEnabled(False)
            self.view.zeta_input.setEnabled(False)
            self.view.wnd_auto.setEnabled(False)
            self.view.wnd_input.setEnabled(False)    

    def run(self):
        """Mostra a janela no ecrã."""
        self.view.show()

    
# Ponto de entrada do programa
if __name__ == "__main__":
    app = QApplication(sys.argv)
    
    # Arranca o maestro
    controller = OtterController()
    controller.run()
    
    sys.exit(app.exec())