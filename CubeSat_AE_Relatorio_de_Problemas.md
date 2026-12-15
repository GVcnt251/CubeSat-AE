# CubeSat-AE — Incidentes, diagnóstico e limitações dos ensaios de bancada

## 15 de dezembro de 2026 — Perda do ponto após um passo

No ensaio A, o ESP32 registou `body_rate` e 71,6°/s no eixo Y à entrada em IDLE. A rotação ainda aumentou depois da ordem de paragem. Nos ciclos imediatamente anteriores, o pedido direto de binário em Y era nulo. O registo desse pedido não mede o binário físico.

A revisão `e40145c` mantém a referência da última imagem aceite durante a travagem. Permite retomar o regresso até 0,120 rad/s quando o excesso de velocidade já terminou. A equipa observou a retoma do seguimento na bancada. Ficam por medir o tempo de recuperação e a permanência na banda em ambos os eixos. Ver a [Secção 7.7 do relatório](docs/report/CubeSat_AE.pdf) e os [dados de bancada](docs/report/README.md).

## Histórico de 3 de dezembro de 2026

O CubeSat consegue receber comandos por Wi-Fi, ler os três controladores moteus, detetar o ponto preto quando este está visível e mover a estrutura no gimbal. Continua por demonstrar o percurso completo em que parte com o ponto fora da imagem, procura autonomamente, encontra-o e fica apontado para ele após parar. Os resultados abaixo referem-se ao equipamento real, salvo indicação de compilação ou simulação.

O ensaio de uma volta de **360° em yaw**, realizado a 3 de dezembro, terminou ao fim de **54,2 s** por excesso de velocidade angular da estrutura (`body_rate`). A roda Z atingiu **400,1 rpm** nas amostras recebidas e a variação acumulada de yaw na transição para IDLE foi de **−0,87°**. O ensaio mostrou que, com esse perfil, a roda conseguia acelerar sem produzir avanço sustentado do cubo. A volta completa e a retenção da orientação final continuam por demonstrar.

## Âmbito e critérios de interpretação

O sistema ensaiado inclui o ESP32-S3, a IMU e o magnetómetro no barramento I²C, a câmara, três rodas de reação ortogonais com controladores moteus em CAN-FD, o gimbal e o posto de controlo. Houve ensaios isolados de rodas, ensaios de atitude da estrutura e ensaios com visão. A configuração de firmware, a fixação da estrutura e a presença de USB variaram conforme o ensaio. Uma falha observada num perfil experimental pode ter outro resultado noutro perfil.

| Evidência | Informação usada no diagnóstico | Limite da leitura |
| --- | --- | --- |
| Consola série do ESP32 | Inicialização I²C e CAN, condição de paragem e confirmação de STOP pelo CAN | O registo disponível depende da ligação USB e do perfil gravado. |
| Telemetria UDP | Modo, máscara CAN, estado da IMU, deteções, referências e medições das rodas | As amostras recebidas podem omitir picos e intervalos perdidos na transmissão. |
| IMU e encoder | A IMU mede a velocidade da estrutura e alimenta a estimativa de atitude. O encoder mede o movimento da roda. | Uma roda pode acelerar sem produzir a rotação esperada da estrutura. Uma velocidade estimada a partir de posição pode diferir da leitura instantânea do moteus. |
| Observação de bancada, vídeo e multímetro | Movimento visível, contacto com a montagem, colocação do alvo e tensão no ponto medido | A observação identifica o que aconteceu naquele ensaio. Medir a tensão sem caracterizar carga e corrente deixa por determinar o comportamento elétrico durante a atuação. |
| Compilação e simulação | Validação do código, protocolo, CAN com SPI simulado e transições de estado | Os ensaios físicos continuam a ser necessários para validar a resposta mecânica e a aquisição do alvo. |

O ACK confirma se o firmware aceitou o comando. A confirmação física exige comparar a referência com a telemetria e acompanhar o resultado até à paragem. Nos registos históricos, o valor `result: done` indica que o guião terminou. A causa de paragem e o movimento medido determinam o resultado do ensaio. [Interface de telemetria e comandos](docs/TMTC_ICD.md)

## Alimentação, USB e arranque

- **Alimentação das rodas difícil de confirmar.** Foram medidos cerca de **4,5 V com USB apenas** e **25 V com a alimentação dos motores ligada**, entre dois pinos na ligação de um moteus. A medição confirma a diferença naquele ponto. Ficam por verificar a tensão nos três controladores sob carga e a queda de tensão durante o arranque. A demo original já tinha mostrado as rodas a funcionar.
- **Porta USB intermitente no Windows.** Houve ocasiões em que só apareciam portas Bluetooth, embora o CubeSat respondesse por Wi-Fi. Voltar a ligar um cabo de dados diretamente ao PC permitiu recuperar a porta USB em vários ensaios. Foi usada a COM9 em ensaios anteriores e a COM8 em 3 de dezembro. Nesta última sessão, a COM8 foi identificada como o ESP32-S3 antes da gravação. A origem das falhas de enumeração ficou por identificar.
- **IMU indisponível após alguns arranques.** O ESP32 chegou a ficar em CALIB com as três rodas no CAN e imagens disponíveis. Há erros de barramento I²C ocupado, timeout e resposta inválida durante a deteção do sensor. Em arranques saudáveis, o firmware identifica o MPU-6500 em 0x69 e o LIS3MDL em 0x1C. Num dos incidentes, desligar totalmente a alimentação durante 15 segundos com o USB fora recuperou a IMU. A causa elétrica do comportamento intermitente ficou por confirmar. [Registo de arranque](../../work/cube-real-build/arranque_track_camera_COM9.txt)

## CAN-FD, rodas e encoder

- **Perda intermitente de resposta dos moteus.** Houve ensaios com **0/3** respostas e outro com **2/3**, em que X ficou ausente e Y e Z responderam. Reiniciar ou regravar o ESP32 recuperou **3/3** nessas ocasiões. O firmware recusa atuar quando falta telemetria de uma roda. O teste de SPI simulado passou nos três barramentos. A origem das perdas observadas no equipamento continua por explicar. [Diagnóstico CAN por UDP](../../work/cube-real-build/ensaio_can_escalonado_udp.json)
- **Recuperação CAN confirmada sem USB.** Num registo saudável, a máscara CAN foi `7` em 230 amostras e a IMU indicou estado válido em todas. Outro registo confirmou as três rodas em 51 amostras com o USB fora. Num primeiro ensaio de telemetria XYZ, o firmware respondeu ao pedido de TRACK com ACK 3. A máscara era `7` nas 181 amostras desse ensaio, pelo que a recusa ocorreu com os três controladores a responder. [Recuperação CAN](../../work/cube-real-build/ensaio_can_escalonado_udp.json) · [Leituras sem USB](../../work/cube-real-build/ensaio_sem_usb.json) · [Pedido de TRACK recusado](../../work/cube-real-build/ensaio_telemetria_xyz_udp.json)
- **Rodas aos solavancos e medições difíceis a baixa velocidade.** Nos primeiros testes, sobretudo em Z, havia pequenas deslocações e cortes por velocidade ou pico do encoder. Num ensaio gravado em vídeo, o registo de Z indicou cerca de **4°** de deslocação da roda e **24 rpm** no instante reportado, com apenas **0,06°** de movimento da estrutura. Houve picos sem rotação autónoma visível e um caso atribuído pelo operador a um toque. Foram testadas variantes de controlo e leitura pelo encoder, incluindo uma correção do sentido. Depois dessa correção, o operador confirmou rotação visível. [Ensaio de Z com vídeo](../../work/cube-real-build/ensaio_roda_Z_video_175712.json) · [Ensaio interrompido por pico do encoder](../../work/cube-real-build/ensaio_rotacao_continua_Z_183114.json)
- **A referência pedida e a velocidade real divergiram em vários ensaios.** Alguns perfis a 700 ou 1500 rpm terminaram cedo por condições iniciais ou proteções, e outros acabaram com a roda bem abaixo da referência. Em ensaios posteriores, X e Z chegaram a cerca de **4786 rpm** e **4896 rpm** respetivamente. A capacidade de girar depressa ficou demonstrada para essas rodas. A hipótese de atrito excessivo dentro de uma roda específica ficou por confirmar. O operador conseguiu rodar Z à mão, com a alimentação cortada, sem notar um ponto a prender. [X com referência de 700 rpm](../../work/cube-real-build/ensaio_X_700rpm_185628.json) · [X perto de 5000 rpm](../../work/cube-real-build/ensaio_X_5000rpm_142434.json) · [Z perto de 5000 rpm](../../work/cube-real-build/ensaio_Z_5000rpm_141849.json)

### Comparação dos ensaios de rotação isolada

Os valores de velocidade nesta tabela são os que o guião reportou na paragem. O pico ao longo de toda a trajetória pode ser diferente.

| Eixo e referência | Velocidade reportada em módulo | Motivo de término registado |
| --- | ---: | --- |
| Z, 700 rpm | 138 rpm | Pico do encoder. [Registo](../../work/cube-real-build/ensaio_Z_700rpm_184313.json) |
| Z, 700 rpm, repetição | 59 rpm | Expiração da ligação. [Registo](../../work/cube-real-build/ensaio_Z_700rpm_185258.json) |
| Z, 700 rpm, outra repetição | 114 rpm | Velocidade angular da estrutura. [Registo](../../work/cube-real-build/ensaio_Z_700rpm_185416.json) |
| X, 700 rpm | 101 rpm | Velocidade angular da estrutura. [Registo](../../work/cube-real-build/ensaio_X_700rpm_185628.json) |
| X, 1500 rpm | 34 rpm | Fim da duração da variante. Várias tentativas anteriores ficaram nas pré-condições. [Recusa inicial](../../work/cube-real-build/ensaio_X_1500rpm_040457.json) · [Ensaio executado](../../work/cube-real-build/ensaio_X_1500rpm_040915.json) |
| Z, rampa até 5000 rpm, repetição | 44 rpm | Expiração da ligação. [Registo](../../work/cube-real-build/ensaio_Z_5000rpm_141220.json) |
| Z, rampa até 5000 rpm, outra repetição | 3598 rpm | Pico do encoder. [Registo](../../work/cube-real-build/ensaio_Z_5000rpm_141451.json) |
| Z, rampa até 5000 rpm, duas séries seguintes | 4896 e 4883 rpm | Fim da duração em ambas. [Primeira série](../../work/cube-real-build/ensaio_Z_5000rpm_141849.json) · [Segunda série](../../work/cube-real-build/ensaio_Z_5000rpm_142033.json) |
| X, rampa até 5000 rpm | 4786 rpm | Fim da duração. [Registo](../../work/cube-real-build/ensaio_X_5000rpm_142434.json) |
| X, degrau de 5000 rpm | 723 rpm | Excursão angular da estrutura de cerca de 7°. [Registo](../../work/cube-real-build/ensaio_X_degrau_5000rpm_142756.json) |
| X, degrau de 5000 rpm, variante com outro critério de excursão | 1496 rpm | Corte por velocidade angular da estrutura, com cerca de 15,7° de movimento registado. [Registo](../../work/cube-real-build/ensaio_X_degrau_5000rpm_sem_corte_angulo_143835.json) |

## Gimbal, equilíbrio e paragem

- **Equilíbrio mecânico inicial deficiente.** O gimbal foi identificado como mal equilibrado e voltou a ser balanceado e calibrado. Num ensaio manual sem atuação, a estrutura ficou aproximadamente onde foi largada. Isso ajuda a verificar o equilíbrio em repouso. A resistência ao arranque em cada eixo e em diferentes atitudes ficou por medir. [Recalibração](../../work/cube-real-build/recalibracao_gimbal_162456.json)
- **Calibração interrompida por movimento.** Duas séries de calibração registaram interrupção por movimento acima da margem admitida. Nesses casos, a dificuldade era obter uma referência de repouso válida. A leitura dos sensores e a calibração em repouso são verificações distintas. [Primeira interrupção](../../work/cube-real-build/calibracao_eixos_154407.json) · [Segunda interrupção](../../work/cube-real-build/calibracao_eixos_154524.json)
- **Rodas a girar com pouco avanço da estrutura.** Rampas suaves e referências baixas deram pouca rotação visível em vários ensaios. O operador observou que o binário aplicado diretamente na demo permitia mover o cubo. Nos testes XYZ houve movimento real de **cerca de 23° a 25°** em alguns perfis. Outros acabaram quase sem deslocação. O comportamento é compatível com atrito estático ou acoplamento entre os eixos do gimbal. Falta medir a contribuição de cada um. [Ensaio XYZ de 10 s](../../work/cube-real-build/ensaio_XYZ_10s_giro_152848.json) · [Ensaio de rotação visível](../../work/cube-real-build/ensaio_XYZ_rotacao_visivel_153337.json)
- **A estrutura continua a poder mover-se ao travar as rodas.** Num ensaio XYZ de 4 s com referência de 2000 rpm, as rodas chegaram a cerca de **1700 rpm** e a estrutura rodou perto de **20°**. Já em IDLE, foi medida uma velocidade angular de até **88°/s** numa amostra. No ensaio de atingir 20° em X, a deslocação após a paragem foi de cerca de **22° em módulo** e o resultado ficou marcado como não validado. A rampa para parar e manter o alvo centrado continua por verificar no TRACK. [Ensaio XYZ de 4 s](../../work/cube-real-build/ensaio_XYZ_2000rpm_4s_153948.json) · [Ensaio de atitude em X](../../work/cube-real-build/ensaio_atitude_X_teto_040Nm_164728.json)
- **Um ensaio em Z teve interferência física.** A rampa com referência de 5000 rpm foi interrompida a cerca de **2066 rpm** por velocidade angular da estrutura. O operador informou que um colega tinha tocado na montagem. Essa tentativa ficou condicionada pelo contacto. [Registo da tentativa](../../work/cube-real-build/ensaio_Z_5000rpm_140958.json)

### Ensaio de atingir e manter 20° em X

As primeiras tentativas para **+20° e −20°** não demonstraram convergência. Uma série com degraus terminou por falta de avanço e assentou em aproximadamente **−0,76°** para um pedido de +20° e **−1,80°** para um pedido de −20°. A variante com degraus maiores assentou perto de **−3,76°**. Sete tentativas sucessivas no mesmo sentido acumularam cerca de **−6,57°** antes de concluir a série. O ensaio que acabou com cerca de **+22,08°** após o corte tinha pedido **−20°**, e o relatório do firmware registou um tempo de permanência no alvo de **0 s**. Estes resultados deixam por validar o sentido, a aproximação ao ângulo pedido e a estabilidade após a paragem. [Degraus nos dois sentidos](../../work/cube-real-build/ensaio_atitude_X_degraus_20g_163733.json) · [Degraus maiores](../../work/cube-real-build/ensaio_atitude_X_degraus_20g_164026.json) · [Degraus acumulados](../../work/cube-real-build/ensaio_atitude_X_degraus_acumulados_20g_164214.json) · [Tentativa com teto de 0,40 N·m](../../work/cube-real-build/ensaio_atitude_X_teto_040Nm_164728.json)

## Câmara, deteção e aplicação de controlo

- **Cadência de imagem baixa ou variável.** O primeiro registo deu **7,82 amostras de visão/s** e **7,93 imagens/s**. As alterações à captura chegaram a cerca de **20,7 amostras de visão/s** e **21 imagens/s** num ensaio. Outro registo intermédio ficou perto de **13 amostras de visão/s** e **10 imagens/s**. A taxa observada na Ground Station depende da captura e da transmissão. [Antes do ajuste](../../work/cube-real-build/fps_antes.json) · [Ensaio perto de 20 fps](../../work/cube-real-build/fps_track_atual.json) · [Registo intermédio](../../work/cube-real-build/fps_track_depois.json)
- **Imagens incompletas com o relógio acelerado da OV5640.** Na comparação de 2 de dezembro, o perfil acelerado registou **76 erros de tamanho de imagem** e **um transbordo do buffer**. Com o relógio padrão do controlador da câmara, a janela observada teve **zero erros de tamanho e zero transbordos**. A consola voltou a mostrar imagens de **61 440 bytes**, face aos **76 800 esperados**, antes da nova gravação de 3 de dezembro. Foi retirada a configuração de relógio acelerado da cópia local. Na janela série observada após a gravação não voltaram a aparecer esses dois erros. A estabilidade da captura e a taxa de imagens durante ensaios prolongados ainda precisam de ser medidas. [Comparação](firmware/build/cam22/comparison.json) · [Consola com o relógio padrão](firmware/build/cam22/default-pll-serial.log) · [Consola com o perfil acelerado](firmware/build/cam22/main-restored-serial.log) · [Configuração da câmara](firmware/main/camera.c)
- **Ponto preto visível sem deteção aceite no perfil inicial.** Uma série registou **0 deteções aceites em 171 amostras**. Com o perfil de contraste do ponto preto ajustado, outra série registou **166 aceitações em 166 amostras**. Na última amostra dessa série, o ponto estava nas coordenadas aproximadas **(244, 142) px**, com erro de imagem de **18,75° na horizontal** e **5,09° na vertical**. A aquisição quando o ponto começa fora da imagem continua por demonstrar. [Perfil inicial](../../work/cube-real-build/ensaio_track_ponto_preto.json) · [Perfil ajustado](../../work/cube-real-build/ensaio_track_ponto_preto_calibrado.json)
- **A procura física nem sempre podia atuar.** O TRACK inicial exigia um alvo recente para aceitar o arranque e estava compilado para atuar só em Z. A versão de procura passou a entrar em SEARCH sem alvo e a admitir os três eixos com o perfil de compilação adequado. A interface da Ground Station também chegou a mostrar «Sem telemetria de 3 rodas» enquanto as tramas XYZ estavam disponíveis numa leitura direta. O painel ainda precisa de apresentar todos os dados reais usados nos diagnósticos. [Firmware de controlo](firmware/main/app_main.c) · [Descodificação da telemetria](groundstation/gs_link.py) · [Ground Station](groundstation/gs_app.py)
- **Contenção da telemetria entre clientes.** O ESP32 devolve a telemetria ao último cliente UDP que enviou um comando. Com a demo e a Ground Station abertas em simultâneo, cada aplicação podia tomar o destino das tramas e mudar a configuração de transmissão. A demo foi suspensa durante os ensaios TRACK. O firmware registou link num ensaio após deixar de receber a renovação dentro do prazo. A causa dessa falha específica de entrega ficou por isolar. [Gestão do cliente UDP](firmware/main/comms.c)
- **Mudança de endereço IP e avisos de envio UDP.** Em 3 de dezembro, o endereço usado no dia anterior deixou de responder. A comunicação foi recuperada ao identificar o novo IP do ESP32 no hotspot. Depois da gravação, a consola registou vários avisos de falha no envio UDP, apesar de a leitura de estado XYZ continuar disponível. No ensaio de yaw foi pedida telemetria a **20 Hz** e suspensa a transmissão de imagens. O motivo de paragem dessa tentativa foi `body_rate`. A relação entre os avisos UDP, o volume de vídeo e as perdas de ligação noutros ensaios permanece por verificar. [Comunicações UDP](firmware/main/comms.c)

### Seguimento quando o alvo já estava na imagem

Nos primeiros testes sem atuação física, a entrada em TRACK e a transmissão de vídeo foram verificadas separadamente. Uma sessão sem USB registou 79 estados válidos das três rodas, 69 deles em TRACK, **139 imagens recebidas** e **zero deteções aceites**. A aquisição visual ficou confirmada num ensaio posterior com o perfil de contraste ajustado. [Ensaio sem USB](../../work/cube-real-build/ensaio_track_sem_usb.json)

Com atuação habilitada em Z, uma sonda terminou por perda de alvo **53 ms** após o arranque. Outros perfis interromperam por velocidade da roda, com leituras reportadas de **11,4 a 14,3 rpm**, ou por perda da renovação. As versões com e sem referência de posição foram ensaios do comando da roda. Uma redução momentânea do erro de imagem tem de ser acompanhada por deteções válidas para sustentar uma conclusão sobre seguimento. [Sonda interrompida por falta de alvo](../../work/cube-real-build/pulso_track_Z_diagnostico_COM9.txt) · [Perfil com compensação](../../work/cube-real-build/ensaio_track_compensado_Z_COM9.txt) · [Perfil com referência de posição](../../work/cube-real-build/ensaio_track_posicao_Z_COM9.txt) · [Perfil ajustado ao alvo](../../work/cube-real-build/ensaio_track_ganhos_alvo_Z_COM9.txt)

## Procura autónoma do ponto

| Ensaio | Problema observado |
| --- | --- |
| Degrau de 5000 rpm com teto de 0,50 N·m | O arranque foi brusco. Uma amostra imediatamente após o regresso a IDLE registou cerca de **95°/s em Y**. |
| Procura com teto de 0,020 N·m | O rumo mudou cerca de **1,5°** e a estrutura voltou a IDLE sem detetar o ponto. |
| Degraus relativos de 45 rpm em Y e Z | O cubo ficou cerca de **42 s** em SEARCH. Y chegou a cerca de **2700 rpm** e Z a **4300 rpm**. A variação de rumo foi de cerca de **2,4°**. A paragem registada foi link. |
| Impulsos de binário independentes em X, Y e Z | O primeiro impulso fez a estrutura mexer. Os picos amostrados foram **0,003, 0,022 e 0,026 N·m**. Y chegou a **10,14°/s**, acima do limite de **8,59°/s**. O firmware registou body_rate e passou a IDLE antes do segundo impulso. As três rodas pararam e o ponto ficou fora da imagem. |

[Relatório anterior de bancada](docs/RELATORIO_ENSAIOS_CUBESAT.md) · [Telemetria do ensaio com impulsos XYZ](../../work/cube-real-build/ensaio_track_impulsos_xyz_20261201_181957.json)

Foi compilada uma variante com impulsos de **20 ms**, teto de **0,018 N·m** por roda e interrupção antecipada de cada impulso ao aproximar-se do limite de movimento. A lógica de interromper o impulso, continuar em SEARCH e permitir o seguinte passou em simulação. Continua por documentar um ensaio físico desta variante específica.

Em 2 de dezembro, um teste de binário em Z produziu cerca de **1,33° de rotação do cubo** e atingiu cerca de **506 rpm na roda**, antes de terminar por `body_rate`. Uma captura distinta de SEARCH mostrou que o cubo regressou a IDLE logo nos primeiros instantes de atuação. Foram testadas configurações de sinal da roda Z e preparada uma rampa com desaceleração entre arranques. A melhoria do sentido de rotação e a capacidade de completar a procura têm de ser verificadas separadamente. [Teste de binário em Z](firmware/build/cam22/rotation-z-torque-20261202-170447.csv) · [Capturas de SEARCH](firmware/build/cam22/track-search-20261202-171935.csv) e [repetição](firmware/build/cam22/track-search-20261202-172930.csv)

## Ensaio de uma volta de 360° em yaw

Em 3 de dezembro foi compilado e gravado por USB um perfil dedicado à volta de yaw, com atuação apenas na roda Z. O arranque foi confirmado em IDLE com a IMU válida e os três controladores CAN disponíveis. Depois de retirar o USB, a inclinação estimada relativamente à referência anterior chegou a cerca de **73° de roll**. O cubo foi reposicionado no gimbal e a IMU foi recalibrada em repouso. A telemetria confirmou o regresso a IDLE antes do comando de rotação.

| Parâmetro ou resultado | Valor e interpretação |
| --- | --- |
| Objetivo | **360° ±2°** em yaw, com velocidade em yaw até **0,7°/s** durante **1 s** para concluir. |
| Referência e proteção do cubo | Referência de até **3,44°/s**. Corte a **8,59°/s** em qualquer eixo ou por perda da IMU, do CAN ou da renovação do comando. |
| Parâmetros da roda Z | Teto de binário de **0,045 N·m**. A fase de aceleração podia terminar após uma variação de **400 rpm** desde o seu início. Na recuperação, a roda devia regressar a **15 rpm ou menos**. O perfil mantinha o limite de comando de **5000 rpm** e o corte de roda a **5200 rpm medidos**. |
| Movimento registado | Pico amostrado de **400,1 rpm** na roda Z. A roda acelerou e desacelerou várias vezes, com pouco avanço acumulado da estrutura. |
| Fim do ensaio | `body_rate` e passagem a IDLE aos **54,2 s**, com **−0,87°** de yaw acumulado. Nenhuma amostra recebida mostrou uma volta completa. |

O corte registado refere-se à velocidade angular do corpo medida pela IMU. A rotação da roda ficou muito abaixo do corte absoluto de **5200 rpm**. As alternâncias de aceleração e recuperação são uma possível explicação para o pouco avanço acumulado. O registo disponível da sessão deixa por confirmar a contribuição do controlo, do atrito e do acoplamento mecânico.

As medições deste ensaio foram verificadas durante a sessão no ficheiro `firmware/build/yaw360/yaw360-20261203-112057.csv`. O CSV já não está na cópia local consultada para esta atualização. Os valores aqui apresentados provêm da leitura desse CSV registada na sessão de bancada.

## Como interpretar as paragens

| Código ou estado | Significado no contexto dos ensaios |
| --- | --- |
| `preconditions_failed` ou ACK de recusa | O guião ou o firmware recusou o arranque. A razão deve ser cruzada com estado, IMU, resposta CAN, rotação inicial das rodas e disponibilidade da câmara. |
| `link` | Expirou a renovação do comando. No TRACK de bancada, a Ground Station tenta renovar a cada **120 ms** e a autorização expira após **450 ms** sem renovação aceite. O código de paragem, por si só, deixa por identificar onde se perdeu a renovação. |
| `imu` ou `wheel_feedback` | O firmware deixou de ter uma medição válida da IMU ou de uma roda. |
| `camera` ou `target` | `camera` indica ausência de imagem recente. `target` indica perda de uma deteção válida na correção ou numa sonda que exige alvo. Na procura autónoma, uma imagem recente sem ponto permite continuar em SEARCH. O código atual usa janelas de **500 ms** para imagem e **160 ms** para a deteção usada no seguimento. |
| `body_rate` | A velocidade angular da estrutura medida pela IMU ultrapassou o limite do perfil ou tornou-se inválida. No TRACK ensaiado, o limiar por eixo era **0,15 rad/s**, aproximadamente **8,59°/s**. |
| `wheel_speed`, `encoder_speed` ou `encoder_peak` | A velocidade medida excedeu o critério daquele perfil. Os ensaios usaram, conforme a variante, a leitura do controlador, uma média calculada a partir da posição ou um pico de encoder. |
| `angle_limit` | A estrutura excedeu a excursão angular definida para o ensaio. É um critério de posição, distinto do corte por velocidade angular. |
| `stalled` | O perfil de atitude terminou por falta de avanço suficiente. O motivo identifica a falta de progresso e deixa em aberto a sua causa mecânica ou de controlo. |
| `centered`, `error_increased`, `idle` ou `duration` | Indicam, respetivamente, erro abaixo do limiar de centragem no código, aumento do erro, saída do modo ou fim da janela de teste. Para concluir que ficou centrado, é preciso verificar a atitude e a deteção depois da paragem. |

[Condições de paragem no firmware](firmware/main/app_main.c) · [Renovação TRACK na Ground Station](groundstation/gs_app.py) · [Registo de paragens por ligação e velocidade](../../work/cube-real-build/ensaio_track_compensado_Z_COM9.txt)

## Diferenças entre a demo, o código e o firmware gravado

- **Problemas de compilação e arranque das aplicações.** Durante a migração de um para três eixos, o firmware ainda dependia temporariamente do núcleo escalar que tinha sido removido. A camada de compatibilidade foi reposta durante a integração. Na bancada, a Ground Station também falhou ao arrancar com um Python sem Matplotlib. Foi aberta com as dependências locais corretas. [Compatibilidade do núcleo](docs/COMPATIBILIDADE_CORE_TEMPORARIA.md)
- **A primeira interface manual não reproduzia o gesto da demo original.** Exigia manter um botão premido. Algumas variantes também aplicavam uma rampa de subida. O cursor agora envia um degrau e mantém a última referência ao largar. Zero e STOP terminam o comando. Uma falha de ligação também termina a atuação.
- **Unidades e configurações diferentes dificultaram a comparação.** O TRACK declara a referência de velocidade em rad/s. **523,60 rad/s correspondem a 5000 rpm** e **544,54 rad/s a 5200 rpm**. O modo manual apresenta rpm diretamente e possui constantes próprias. Numa comparação, a cópia local já indicava **1,00 N·m** para o modo manual, enquanto o firmware então ligado reportava **0,50 N·m**. O teto de binário é um máximo de comando. É a telemetria que mostra o binário efetivo e o tempo de subida. [Constantes das rodas](firmware/main/wheel.h) · [Demo e interpretação da telemetria](groundstation/evoleo_demo.py)
- **Houve versões diferentes no repositório, no ficheiro compilado e no ESP32.** Numa fase anterior, a cópia do Ambiente de Trabalho estava desfasada, faltavam ficheiros de comando manual e havia um conflito em `comms.c`. O trabalho de bancada foi registado no [PR #20](https://github.com/GVcnt251/CubeSat-AE/pull/20). A cópia consultada em 3 de dezembro tem como base o commit `5592100` e alterações locais. O código dedicado ao ensaio de yaw foi retirado da cópia local após o teste. A última gravação confirmada no ESP32 continua a ser a do perfil experimental de yaw.
- **O editor apresentou blocos de bancada a cinzento.** O IntelliSense lia a configuração do build normal. O perfil experimental tinha outra configuração de compilação, que ativava esses blocos. Esta diferença afetava a análise visual no editor. O build efetivamente gravado foi confirmado pela compilação, pela gravação e pela resposta do cubo.
- **O ambiente ESP-IDF dificultou a repetição do build fora do terminal configurado.** Houve falhas de resolução do ambiente Python, do ficheiro de restrições de dependências e da variável da versão do ESP-IDF. O build do ensaio terminou com sucesso depois de indicar explicitamente a instalação e o ambiente Python do ESP-IDF 6.1. Estes erros ocorreram no PC antes da compilação do firmware.
- **A Ground Station tinha argumentos de arranque duplicados.** As opções `--baud` e `--img-every` estavam declaradas duas vezes. A cópia local passou a declará-las uma vez e passou a apresentar a máscara CAN recebida nas tramas XYZ quando está ligada ao cubo. O ensaio de yaw foi comandado pelo cliente de diagnóstico por UDP. O comportamento atualizado da interface gráfica fica por validar nesse ensaio. [Ground Station](groundstation/gs_app.py)

## Questões em aberto

| Questão por fechar | Evidência necessária |
| --- | --- |
| Alimentação e arranque intermitente | Registar, para cada tentativa, a origem da alimentação, a tensão nos três moteus sob carga, a enumeração USB, o resultado da sondagem I²C e a máscara CAN. Comparar arranques com e sem falha nas mesmas condições. |
| Perdas de renovação durante TRACK | Correlacionar os instantes de envio, ACK e motivo de paragem. Registar o cliente ativo e a configuração de vídeo para distinguir perda de comandos de competição pela telemetria. |
| Estabilidade da câmara | Usar o relógio padrão, registar imagens completas, erros de tamanho e transbordos ao longo de um ensaio prolongado. Medir a cadência de captura e a taxa de imagens recebidas pela Ground Station. |
| Binário necessário e resposta nos três eixos | Medir, em cada sentido, o menor impulso que produz movimento repetível da estrutura. Registar o sentido e a rotação nos outros eixos e repetir em mais de uma atitude inicial. |
| Rotação de aproximadamente 20° e retenção | Medir o erro antes e depois de travar, confirmar o sentido e registar o tempo dentro da tolerância do ensaio com a estrutura estabilizada. |
| Uma volta em yaw | Registar yaw acumulado sem saltos em ±180°, velocidade angular nos três eixos e RPM e binário pedidos e medidos da roda Z. Identificar os instantes de aceleração, recuperação e corte. Confirmar o ângulo final após estabilização. |
| Sequência de impulsos de procura | Mostrar vários impulsos consecutivos, com avanço útil do campo da câmara, telemetria válida e motivo de paragem registado. Esta é a validação física em falta para a variante de 20 ms. |
| Aquisição e centragem do ponto | Iniciar com o ponto fixo fora da imagem. Registar a trajetória de procura, a primeira deteção aceite, a transição para correção e a posição do ponto depois de a estrutura parar. |

Para repetir uma série, associar cada ficheiro de telemetria à versão efetivamente gravada, perfil de ensaio, configuração do gimbal, posição inicial do alvo e eixos autorizados. No gráfico ou CSV, guardar a mesma base de tempo para RPM pedidas e medidas, binário, atitude, velocidade angular, imagem e motivo de paragem.

## Localização dos registos

Os registos de 2 de dezembro sobre a câmara e SEARCH estão em `firmware/build/cam22` nesta cópia local. As referências a `work/cube-real-build` identificam a localização histórica dos registos mais antigos. Esses ficheiros não foram encontrados nesta cópia e devem ser reunidos antes de os citar como anexos numa entrega. O CSV da volta de yaw também precisa de ser recuperado para anexar os dados brutos. A descrição da implementação e o primeiro ensaio de impulsos também estão no [PR #20](https://github.com/GVcnt251/CubeSat-AE/pull/20).
