# Ferramenta de Análise de Estabilidade e Controle Direcional (YMD)

Aplicação desenvolvida em MATLAB para análise de dinâmica lateral de veículos (com foco em protótipos Fórmula SAE), baseada no **Diagrama de Momento de Yaw (YMD)** e no modelo de pneu **Fórmula Mágica MF 5.2**.

## Para que serve

Permite avaliar quantitativamente o comportamento direcional de um veículo em regime permanente a partir dos seus parâmetros de projeto e *setup*:

- **Gerar o Diagrama de Momento de Yaw (YMD)** relacionando aceleração lateral ($a_y$) e momento de guinada ($N$) para diferentes ângulos de deriva ($\beta$) e esterçamento ($\delta$).
- **Calcular índices de Estabilidade ($N_\beta$) e Controle ($N_\delta$)** em qualquer ponto $(\beta, \delta)$ de interesse.
- **Simular alterações de setup** (massas, geometria, molas, barras antirrolagem, aerodinâmica, cambagem, convergência, Ackermann e pneu).
- **Comparar configurações**, salvando setups e exportando o histórico para Excel (`Comparativo_Setups_YMD.xlsx`).
- **Executar estudos paramétricos (DoE)** via botão **DoE** para varredura de parâmetros.

## Como rodar

### Opção 1 — Executável standalone (Windows)

- **Se você já tem MATLAB (R2026a) ou MATLAB Runtime (R2026a) instalado:** basta dar duplo clique em `release/build/V_GUI_App.exe`.
- **Se você não tem MATLAB instalado:** execute `release/package/MyAppInstaller.exe`. O instalador configura o aplicativo e baixa automaticamente o **MATLAB Runtime (R2026a)** gratuito.

### Opção 2 — Código-fonte no MATLAB

1. Abra o MATLAB e defina a pasta `Code/` como diretório atual (*Current Folder*).
2. Execute `V_GUI_App` na *Command Window* (ou dê duplo clique em `Code/V_GUI_App.mlapp` e clique em **Run**).

## Estrutura do repositório

| Pasta / Arquivo | Descrição |
| --- | --- |
| `release/package/MyAppInstaller.exe` | Instalador do aplicativo para Windows (instala o app e o MATLAB Runtime R2026a) |
| `release/build/V_GUI_App.exe` | Executável standalone (duplo clique se já tiver MATLAB ou MATLAB Runtime R2026a) |
| `Code/V_GUI_App.mlapp` | Interface gráfica principal (ponto de entrada no MATLAB) |
| `Code/app2.mlapp` | Módulo de Projeto de Experimentos (DoE) |
| `Code/*.m` | Rotinas do modelo dinâmico (`YM2.m`, `normal_load.m`, `Eval_TIR.m`, `draw_YMD.m`, `recalculate_and_draw.m`, `update_results_panel.m`) |
| `Code/Hoosier *.mat` | Conjuntos de parâmetros dos pneus disponíveis |
