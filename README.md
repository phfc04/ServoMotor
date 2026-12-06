# Controle Digital de Posição de Servomotor (SEL0359)

Projeto final da disciplina **SEL0359 — Laboratório de Controle Digital** (2.º Semestre de 2026 — EESC-USP), focado na modelagem, identificação empírica e controle em malha fechada da posição angular ($0^\circ$ a $180^\circ$) de um motor DC utilizando **ESP32 DevKit v1** e **MATLAB**.

## Visão Geral do Sistema

* **Planta:** Protótipo didático de servomotor com motor DC acionado por ponte H (mini L298N) e fonte externa de $+5\,\text{V}$ ($\ge 500\,\text{mA}$).
* **Sensor de Realimentação:** Potenciômetro linear de $50\,\text{k}\Omega$ alimentado em $3{,}3\,\text{V}$, com leitura analógica no pino `D34`.
* **Controlador e Comunicação:** Microcontrolador **ESP32 DevKit v1** operando com período de amostragem $T_s = 10\,\text{ms}$ e comunicação serial a `115200` baud com scripts de aquisição e análise no **MATLAB**.
* **Pinagem Principal:**
  * `D34` (`GPIO 34`): Leitura analógica da posição angular do eixo.
  * `D18` / `D19`: Saídas de PWM (`IN1` / `IN2`) para acionamento da ponte H.

## Estrutura do Repositório

```text
├── firmware/
│   ├── calibration_DC_motor_esp32.ino        # Calibração (0°, 90°, 180°), média móvel (500 amostras) e teste de PWM/dead-zone
│   ├── prbs_DC_motor_esp32_v2.ino            # Geração de sinal PRBS (LFSR 7 bits, Ts_prbs = 50 ms) para identificação
│   └── control_DC_motor_esp32.ino            # Controlador PID/PD digital em malha fechada (Ts = 10 ms) com compensação de dead-zone
├── matlab/
│   ├── serial_noise_ident_servomotor_data_sampling.m   # Aquisição de ruído do sensor (50 s), histograma e ajuste gaussiano
│   ├── serial_prbs_servomotor_data_sampling.m          # Aquisição de dados entrada/saída sob excitação PRBS
│   ├── identifica_servomotor_pidtuner.m                # Identificação de função de transferência (tfest/lsim) e análise em espaço de estados
│   ├── serial_PD_control_servomotor_data_sampling.m    # Ensaios de malha fechada, envio de ganhos/setpoints e datalogger
│   ├── sim_servomotor_ss.m                             # Simulação em espaço de estados (LQR aumentado + filtro de Kalman)
│   └── simula_servomotor_tracking_ss.m                 # Simulação de rastreamento em espaço de estados com parâmetros identificados
└── docs/
    ├── projeto_final_servomotor_Controle_Digital.pdf   # Escopo e requisitos de entrega do projeto final
    └── projeto_servomotor_Controle_Digital.pdf         # Roteiro experimental completo e questões do relatório
