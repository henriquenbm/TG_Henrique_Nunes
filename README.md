# Ferramenta de Análise de Estabilidade e Controle Direcional (YMD)

Aplicação em MATLAB para análise de dinâmica lateral de veículos (foco em protótipos Fórmula SAE) baseada no **Diagrama de Momento de Yaw (YMD)** e no modelo de pneu **Fórmula Mágica MF 5.2**.

## Para que serve

A ferramenta permite avaliar quantitativamente o comportamento direcional de um veículo em regime permanente a partir dos seus parâmetros de projeto e acerto (*setup*):

- **Gerar o Diagrama de Momento de Yaw (YMD)** relacionando aceleração lateral ($a_y$) e momento de guinada ($N$) para diferentes ângulos de deriva ($\beta$) e esterçamento ($\delta$).
- **Calcular índices locais de Estabilidade ($N_\beta$) e Controle ($N_\delta$)** em qualquer ponto $(\beta, \delta)$ de interesse.
- **Simular alterações de setup** em tempo real (massas, geometria, molas, barras antirrolagem, aerodinâmica, cambagem, convergência, Ackermann e modelo de pneu).
- **Comparar configurações**, salvando setups e exportando o histórico para planilha Excel (`Comparativo_Setups_YMD.xlsx`).
- **Executar estudos paramétricos (DoE)** para observar a variação dos resultados ao longo de uma faixa de valores de um parâmetro.

## Requisitos

- **MATLAB** R2022a ou superior (sem necessidade de toolboxes adicionais).
- Todos os arquivos `.mlapp`, `.m` e `.mat` mantidos na mesma pasta.

## Como rodar

1. Abra o MATLAB e defina esta pasta (`TG_Henrique_Nunes`) como o diretório atual (*Current Folder*).
2. Inicie a aplicação de uma das formas abaixo:
   - Na *Command Window*, execute:
     ```matlab
     V_GUI_App
     ```
   - Ou dê duplo clique em `V_GUI_App.mlapp` e clique em **Run**.
3. Na interface aberta, ajuste os parâmetros do veículo e o pneu desejado para atualizar o YMD automaticamente.
   - Use **Save** e **Export to Excel** para registrar e exportar comparações de setup.
   - Clique em **DoE** para abrir o módulo de varredura de parâmetros.

## Arquivos principais

| Arquivo | Função |
| --- | --- |
| `V_GUI_App.mlapp` | Interface gráfica principal (ponto de entrada) |
| `app2.mlapp` | Módulo de Projeto de Experimentos (DoE), aberto pela interface principal |
| `YM2.m` | Modelo de 4 rodas para cálculo de aceleração lateral e momento de yaw |
| `normal_load.m` | Cálculo de cargas verticais e transferência lateral de carga |
| `Eval_TIR.m` | Modelo de pneu Fórmula Mágica MF 5.2 |
| `draw_YMD.m` / `recalculate_and_draw.m` / `update_results_panel.m` | Geração do gráfico YMD e cálculo de $N_\beta$ e $N_\delta$ |
| `Hoosier *.mat` | Dados de parâmetros dos pneus disponíveis |
