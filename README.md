Simulador Interativo Otter USV - Projeto DINAV 

Instituto Superior de Engenharia do Porto (ISEP) Unidade Curricular: Dinâmica e Navegação (DINAV) - 2º Semestre

Autor: Diogo Pinto dos Santos | Número: 1211280

Baseado em: Python Vehicle Simulator (Prof. Thor I. Fossen)

Sobre o Projeto

Este projeto consiste no desenvolvimento de uma Interface Gráfica (GUI) avançada e de um sistema de validação física para o modelo do veículo de superfície não tripulado Otter USV.

O objetivo principal foi transformar um script de simulação estático numa aplicação de software interativa, segura e baseada em princípios robustos de Engenharia de Software, aplicando conceitos de Dinâmica de Navios e Teoria de Controlo.


Arquitetura de Software (Padrão MVC)

A aplicação foi construída utilizando o padrão arquitetural Model-View-Controller (MVC), garantindo uma separação total entre a interface do utilizador e o motor matemático do Fossen:

    Model (otter.py): Gere a lógica de negócio e os dados físicos. Implementa um forte encapsulamento através de Getters e Setters (@property). Todos os setters incluem regras de validação física (ex: impedir massas negativas ou limites de flutuabilidade) e desencadeiam a re-computação de matrizes hidrodinâmicas quando alterados.

    View (view.py): Construída com PyQt6, é a interface gráfica com o utilizador. Apresenta os controlos agrupados de forma lógica (Física, Navegação, Simulação) e reage em tempo real às interações.

    Controller (controller.py): O "cérebro" da aplicação. Lê os dados da View, aplica as Leis de Segurança Globais (Dinâmica e Cinemática) e, se os valores forem seguros, injeta-os no Model antes de invocar a simulação numérica.

Principais Funcionalidades Adicionadas
1. Central de Segurança GNC (Guidance, Navigation & Control)

Para evitar falhas na integração numérica de Euler ("explosões matemáticas" ou overflows em matrizes do Numpy), o Controller avalia fisicamente as intenções do utilizador antes da simulação:

    Escudo de Trim: Calcula o Momento (Massa x Posição) e bloqueia a simulação se houver risco de o barco afocinhar/capotar (Momento > 15 kg.m).

    Escudo de Ressonância: Bloqueia a simulação se a relação entre a Frequência Natural (wn) e o Rácio de Amortecimento (zeta) for destrutiva para o tempo de amostragem.

    Escudo Ambiental: Impede a execução se a velocidade da corrente exceder as capacidades físicas do casco do Otter (> 2.5 m/s).

2. Indicadores de Estabilidade em Tempo Real

A interface calcula e exibe feedback imediato antes da simulação arrancar:

    Calado Estimado (T): Calculado via Princípio de Arquimedes com base na carga e na densidade da água (Doce vs. Salgada).

    Semáforo de Segurança: Alertas visuais (Verde/Amarelo/Vermelho) para o estado do casco.

    Diagnóstico do Controlador PID: Classifica automaticamente o sistema como Subamortecido, Criticamente Amortecido ou Sobreamortecido consoante o valor de zeta.

    Cálculo Automático de wn_d: Aplicação da regra de ouro de controlo, onde o Modelo de Referência pode ser gerado automaticamente como wn / 5.

3. Controlo Dinâmico da Simulação

    Possibilidade de alterar o Sample Time e o Número de Iterações (N) diretamente na UI, permitindo ao utilizador escolher entre simulações longas de trajetória ou simulações de alta precisão de passo numérico.

    Capacidade de alternar entre o modo headingAutopilot (com PID) e stepResponse (teste em malha aberta aos propulsores).

Instalação e Execução
Pré-requisitos

    Python 3.8 ou superior.

Instalação das Dependências

Na raiz do projeto, instale as bibliotecas necessárias correndo o seguinte comando no terminal:

pip install -r requirements.txt

(Nota: O ficheiro requirements.txt inclui dependências fundamentais como numpy, matplotlib e PyQt6).
Como Iniciar

Navegue até à pasta vehicles (onde se encontra o ficheiro controller) e execute:

python controller.py

Guia de Uso Rápido

    Zona de Física: Ajuste a Carga Útil, o Tipo de Água e a posição da carga. Observe os Indicadores de Estabilidade a reagirem em tempo real.

    Zona de Navegação: Defina o Rumo Desejado, a força dos motores e sintonize o seu PID (wn e zeta).

    Simulação: Clique em INICIAR SIMULAÇÃO. O sistema irá validar a física. Se aprovado, irá gerar a visualização 3D animada dentro do próprio painel e abrir as janelas de gráficos clássicas do Matplotlib.

    Limpeza: Clique em FECHAR GRÁFICOS / LIMPAR para fechar as janelas pop-up e repor a interface para um novo teste.

Conclusão

Este projeto demonstra a aplicação prática de Engenharia de Software a problemas de Engenharia Eletrotécnica e de Automação, resultando numa ferramenta robusta, didática e livre de crashes imprevistos.