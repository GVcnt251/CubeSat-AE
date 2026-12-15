# CubeSat-AE — Integração e ensaios de bancada

Para os ensaios de 15 de dezembro, consultar o [relatório final](report/CubeSat_AE.pdf) e o [registo das três tentativas](report/README.md).

## Histórico

Ensaios de 1 e 2 de dezembro. Perfil de bancada revisto em 3 de dezembro de 2026.

## Objetivo

Validar a cadeia câmara → TRACK → rodas de reação no gimbal. No primeiro ensaio, o ponto preto fica fixo fora do campo inicial. O CubeSat deve procurar autonomamente, compensar a rotação nos três eixos e passar à correção de pontaria quando a câmara detetar o ponto.

## Alterações

- **Firmware e sensores.** Integração das três rodas moteus com MCP2518FD, leitura de velocidade, posição, binário e falhas, mapeamento e diagnóstico da IMU e ajuste da cadência de captura. Os modos de ensaio físico usam opções de compilação dedicadas.
- **Comandos e telemetria.** Estado das três rodas, comandos manuais e renovação do comando TRACK por UDP. O código de procura aceita o arranque com imagem válida e sem alvo. O motivo de paragem pode ser consultado pelo par `TC_TRACK_STOP_REASON` / `TM_TRACK_STOP_REASON`.
- **Ground Station e demo manual.** Comando local por Wi-Fi, leitura do estado das rodas e demo EVOLEO com cursores de velocidade e binário. O cursor aplica a referência em degrau e mantém o último valor ao largar. Zero e STOP terminam o comando. A perda de renovação termina a atuação.
- **Procura no TRACK.** Os ensaios abaixo usaram impulsos de binário ou degraus de velocidade. O perfil `track-hold-v4` faz a varredura de azimute e elevação com referências de velocidade nos três moteus.
- **Transição para pontaria.** Nos ensaios históricos, uma deteção recente aceite pelo estimador iniciava a correção com um degrau até 5000 rpm e teto de 0,50 N·m. O perfil atual aplica a malha progressiva descrita abaixo.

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

O perfil `track-hold-v4` usa o ID 1 em cada um dos três barramentos CAN independentes, com sinais X/Y/Z de +1/+1/−1. O ficheiro `firmware/sdkconfig.track-bench` reproduz esta seleção. O ensaio começa em IDLE, com a IMU disponível, máscara CAN igual a 7 e imagem recente sem o ponto. Na Ground Station, a ligação UDP ao CubeSat renova TRACK a cada 120 ms depois do ACK ao pedido.

Para compilar a partir de `firmware`, num terminal ESP-IDF 6.1 em PowerShell, usar um diretório de build dedicado. A configuração existente nesse diretório tem precedência sobre os defaults.

```powershell
idf.py -B build/track-xyz -D IDF_TARGET=esp32s3 -D SDKCONFIG="$PWD/build/track-xyz/sdkconfig" -D "SDKCONFIG_DEFAULTS=sdkconfig.defaults;sdkconfig.track-bench" -D PROJECT_VER=track-hold-v4 -D CUBE_TRACK_LIVE=ON -D CUBE_TRACK_LIVE_AXES=7 -D CUBE_TRACK_DARK_TARGET=ON -D CUBE_BENCH_TRACE=ON -D CUBE_WHEEL_MANUAL=ON -D CUBE_GIMBAL_TEST=OFF build
```

Registar a atitude, a velocidade angular da estrutura, as RPM e o binário medidos por roda, as deteções aceites e o motivo de paragem. O ensaio termina com sucesso quando a estrutura varre a cena, encontra o ponto fixo e passa à correção. A velocidade máxima atingida pelas rodas é uma medida do ensaio.

### Captura para o próximo ensaio

SEARCH pede 0,060 rad/s em torno da vertical da bancada e corrige simultaneamente o desvio da inclinação inicial. A procura mantém a elevação. Perto de 7 rev/s de referência na roda dominante, inverte o sentido se o avanço em yaw descer abaixo de 25% do pedido. Com pouco avanço, cada eixo pode receber binário adicional progressivo até 0,060 N·m em quatro segundos enquanto o encoder acompanha a rampa. O reforço diminui junto do teto de referência de 8 rev/s.

Quando o estimador aceita o alvo, a pontaria minimiza o desvio entre a direção do ponto e o eixo ótico da câmara, compensando a atitude atual. Quando uma imagem completa deixa de dar uma deteção aceite, guarda a atitude e mantém-na por 3 s. Uma nova deteção aceite retoma a pontaria. Se a oclusão persistir, retoma SEARCH. Durante um empurrão que exceda 18°/s, amortece a rotação. Ao baixar de 0,060 rad/s, retoma a pontaria ou mantém a atitude atingida até voltar a ver o alvo. Na captura da v1 o motivo registado foi `target` aos 41,008 s, com 311 renovações e intervalo máximo de 193,2 ms.

O giroscópio e a geometria usam rad/s e radianos. A referência angular por eixo tem teto de 0,060 rad/s. O comando de roda usa rev/s, com aceleração até 4 rev/s² e uma banda de avanço de 0,5 rev/s face à leitura CAN. Os campos do protocolo mantêm as unidades definidas no ICD. O CSV de bancada inclui também `body_rate_*_rev_s`, `wheel_*_rev_s` e `requested_*_rev_s`. O painel do CubeSat por UDP mostra velocidade medida e pedida em rev/s.

| Proteção | Perfil normal de bancada |
|---|---|
| Velocidade da roda | Referência TRACK até 8 rev/s (480 rpm). Corte às 3500 rpm medidas. |
| Binário por roda | Teto total de 0,045 a 0,40 N·m em quatro segundos de procura com avanço insuficiente. O reforço explícito até 0,060 N·m conta para esse total. Na pontaria o teto é 0,045 N·m. O modo manual admite até 0,40 N·m por roda. |
| Velocidade angular do cubo | Em TRACK, amortecimento a 0,050 rev/s (18°/s) em qualquer eixo. O limite excedido durante 2 s consecutivos ou uma leitura não finita termina TRACK. Os ensaios manuais e dedicados do gimbal conservam o limiar anterior de 0,15 rad/s. |
| Comunicação e sensores | Renovação TRACK em 450 ms, watchdog moteus de 50 ms, confirmação STOP por CAN. A perda da IMU, do feedback CAN ou do fluxo de imagens termina TRACK. Uma perda de deteção com a câmara operacional permite reaquisição. |

O corte anterior de 8,59°/s terminou uma procura com 10,14°/s medidos em Y. As capturas locais de 2 de dezembro também incluem picos após a decisão de paragem. O novo valor de 18°/s é um parâmetro experimental do controlo do corpo. Na captura da v2, X e Y chegaram a cerca de 50 rev/s e a paragem foi por velocidade do corpo em Y. A v3 reserva uma margem maior com referência máxima de 8 rev/s. O repositório privado dos colegas não estava disponível para confirmar os valores usados no outro cubo.

O teste `sim/test_track_pointing.c` exercita as rampas e a conservação das referências, os limites em ambos os sentidos, a inversão da varredura e a transição de procura para centragem num modelo de gimbal sem atrito. O ensaio físico deve verificar o avanço da imagem e o erro de centragem depois da primeira deteção.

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
