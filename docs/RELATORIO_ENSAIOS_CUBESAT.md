# CubeSat-AE — Integração e ensaios de bancada

1 de dezembro de 2026

## Objetivo

Validar a cadeia câmara → TRACK → rodas de reação no gimbal. No primeiro ensaio, o ponto preto fica fixo fora do campo inicial. O CubeSat deve procurar autonomamente, compensar a rotação nos três eixos e passar à correção de pontaria quando a câmara detetar o ponto.

## Alterações

- **Firmware e sensores.** Integração das três rodas moteus com MCP2518FD, leitura de velocidade, posição, binário e falhas, mapeamento e diagnóstico da IMU e ajuste da cadência de captura. Os modos de ensaio físico usam opções de compilação dedicadas.
- **Comandos e telemetria.** Estado das três rodas, comandos manuais e renovação do comando TRACK por UDP. O código de procura aceita o arranque com imagem válida e sem alvo. O motivo de paragem pode ser consultado pelo par `TC_TRACK_STOP_REASON` / `TM_TRACK_STOP_REASON`.
- **Ground Station e demo manual.** Comando local por Wi-Fi, leitura do estado das rodas e demo EVOLEO com cursores de velocidade e binário. O cursor aplica a referência em degrau e mantém o último valor ao largar. Zero e STOP terminam o comando. A perda de renovação termina a atuação.
- **Procura no TRACK.** A versão proposta usa impulsos de binário nos eixos X, Y e Z. A partir do erro entre as velocidades angulares desejadas e as medidas pela IMU, calcula um binário com sinal e amplitude próprios para cada roda. A procura muda azimute e elevação enquanto corrige o roll em relação à atitude inicial. Os parâmetros de partida são impulsos de 60 ms a cada 100 ms e teto de 0,045 N·m por roda. Precisam de validação no gimbal.
- **Transição para pontaria.** Uma deteção recente aceite pelo estimador transfere o controlo para o TRACK. A referência de correção é um degrau até 5000 rpm com teto de 0,50 N·m. Os cortes de velocidade da roda, velocidade angular da estrutura, perda de telemetria e presença de imagem continuam a aplicar-se. A paragem gradual ao centrar ainda precisa de validação no equipamento.

## Resultados no equipamento

| Configuração ensaiada | Resultado |
|---|---|
| Arranque com a câmara a mostrar uma cena sem o ponto | O ESP32 aceitou TRACK e entrou em `SEARCH`. A telemetria confirmou a IMU e as três rodas disponíveis antes da atuação. |
| Degrau de 5000 rpm na procura, com teto de 0,50 N·m | O primeiro arranque foi brusco. Uma amostra imediatamente após a transição para IDLE registou cerca de 95°/s em Y e a roda Z perto de 826 rpm. O ponto ficou fora da imagem. |
| Teto de procura reduzido para 0,020 N·m | A estrutura mudou cerca de 1,5° em rumo e voltou a IDLE sem detetar o ponto. |
| Degraus relativos de 45 rpm em Y e Z, com teto de 0,020 N·m | Cerca de 42 s em `SEARCH`. Y chegou a cerca de 2700 rpm e Z a 4300 rpm em módulo. O rumo variou cerca de 2,4°. O firmware registou `link` como motivo da paragem e a telemetria confirmou depois IDLE com as três rodas paradas. |
| Impulsos de binário independentes em X, Y e Z | O ESP32 aceitou TRACK sem alvo. No primeiro impulso, os picos amostrados de binário foram 0,003, 0,022 e 0,026 N·m em X, Y e Z. A velocidade angular medida em Y chegou a 10,14°/s, acima do limite de 8,59°/s. O firmware registou `body_rate` e passou a IDLE antes do segundo impulso. O ponto continuou fora da imagem e foi confirmada a paragem das três rodas. |

Os degraus de velocidade mostraram que as rodas conseguem acelerar e que o firmware consegue permanecer em procura sem uma deteção. O gimbal avançou pouco em relação ao necessário para procurar a sala, mesmo com as rodas a alta rotação. O primeiro impulso direto em binário deslocou a estrutura, mas a proteção atuou antes de se poder validar uma sequência de impulsos ou a aquisição do ponto.

## Repetição

Para ensaiar a procura com as três rodas, compilar o firmware para ESP32-S3 com o perfil de pinos do banco e as opções `CUBE_TRACK_LIVE=ON`, `CUBE_TRACK_LIVE_AXES=7`, `CUBE_TRACK_DARK_TARGET=ON` e `CUBE_GIMBAL_TEST=OFF`. Na Ground Station, usar a ligação do CubeSat com `--track-keepalive`. A imagem inicial deve mostrar uma cena sem o ponto e a telemetria deve indicar IDLE, IMU disponível e resposta CAN dos três eixos.

Registar a atitude, a velocidade angular da estrutura, as RPM e o binário medidos por roda, as deteções aceites e o motivo de paragem. O ensaio termina com sucesso quando a estrutura varre a cena, encontra o ponto fixo e passa à correção. A velocidade máxima atingida pelas rodas é uma medida do ensaio.

### Captura para o próximo ensaio

Acrescentar `-DCUBE_BENCH_TRACE=ON` ao build de bancada. Para as rampas manuais, incluir também `-DCUBE_WHEEL_MANUAL=ON`. Usar o perfil real de CAN e IMU dos ensaios anteriores.

Para confirmar os sinais, fechar a Ground Station, deixar o cubo em IDLE com a roda parada e testar uma roda de cada vez. A partir da raiz do repositório, substituir `IP_DO_CUBO` pelo IP da bancada. Os dois comandos exemplificam rampas curtas de sinais opostos para X. Escolher as referências de acordo com o ensaio e confirmar o repouso entre execuções.

```powershell
python groundstation/bench_trace.py --host IP_DO_CUBO ramp X cubo_x_pos.csv --rpm 60
python groundstation/bench_trace.py --host IP_DO_CUBO ramp X cubo_x_neg.csv --rpm -60
```

O comando pede subida, 0,3 s no patamar, descida e IDLE. É possível ajustar a duração de cada rampa com `--ramp-seconds` (0,5 a 2 s). O firmware valida a autorização e o estado da roda em cada ciclo. Um erro de execução ou Ctrl+C termina o envio de referências e pede IDLE. Em caso de interrupção da ligação, a autorização no firmware expira. Guardar um CSV de cada ensaio antes de iniciar outro.

Para a captura de TRACK, usar a Ground Station com `--track-keepalive` como antes. Depois de o firmware terminar o ensaio, exportar o que ficou no ESP32:

```powershell
python groundstation/bench_trace.py --host IP_DO_CUBO download cubo_track.csv
```

O CSV contém duas séries no mesmo relógio do ESP32. `overview` guarda até 128 amostras, uma a cada 40 ms ou mais, e cobre a rampa completa nas condições nominais. `stop` guarda até 128 ciclos do controlador (200 Hz nominais), terminando cerca de 400 ms após a decisão de paragem. `relative_to_stop_us` indica o tempo de cada amostra em relação a essa decisão. Os dados CAN têm a sua própria idade, em `feedback_age_*_us`. Para calcular aceleração da roda, usar apenas respostas válidas e distinguir respostas CAN novas das amostras repetidas. O binário explícito pedido está em `feedforward_*_nm`; em controlo de velocidade a referência está em `requested_*_rpm` e o teto em `torque_limit_*_nm`.

Para diagnosticar `link`, comparar `stop_elapsed_us` com `last_keepalive_elapsed_us` e consultar o maior intervalo aceite durante o ensaio em `max_keepalive_gap_us`. O primeiro intervalo conta desde o início de TRACK. A memória conserva uma captura por vez e é volátil.
