# Demonstração física de 15 de dezembro

[Relatório final](CubeSat_AE.pdf) · [Firmware e40145c](https://github.com/GVcnt251/CubeSat-AE/tree/e40145c) · [Dados usados na Figura 9](data/track-20261215.csv)

O extrato conserva os tempos do ESP32 em milissegundos e os estados das 903 amostras em TRACK (modo 5) do ficheiro `cubo_20261215_160940.csv`. A, B e C correspondem aos três intervalos em TRACK, por ordem de registo. O relógio reiniciou entre A e B. Para cada intervalo, a figura subtrai o tempo da primeira amostra. O campo `trk` vale 1 em LOCKED, 2 em COAST e 3 em SEARCH. LOCKED indica uma deteção recente. O ficheiro não permite verificar a centragem nos dois eixos nem identificar por si só o firmware.

| Vídeo a gravar | O que mostrar | Ligação |
| --- | --- | --- |
| 1 · Procura e fixação | Passo, passagem rápida, inversão e retoma do seguimento | Por inserir |
| 2 · Recuperação | Cinco segundos de alinhamento, perturbação de 25° e regresso | Por inserir |

Para atualizar o Anexo B, preencher os dois campos `\video{}` de [ensaios.tex](latex/ensaios.tex) com os links de visualização. Registar o minuto e o segundo dos ensaios. Compilar `CubeSat_AE.tex` na pasta `latex` com XeLaTeX duas vezes ou com Tectonic. Substituir o PDF deste diretório pela versão recompilada.
