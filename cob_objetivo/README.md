# COB_OBJETIVO — Dontpad — cópia integral

Cópia integral das páginas do Dontpad `https://dontpad.com/COB_OBJETIVO`, feita em 10/12/2026. Nada foi editado ou apagado no Dontpad. Códigos copiados **verbatim** (erros e peculiaridades do original preservados, não corrigidos).

## O que já está no GitHub (W3nd311c/robotica, commit 1b3d846, 10/12/2026)

- `lego_spike.py` — 289 linhas, compile OK
- `rcu.py` — 146 linhas, compile OK

## Páginas copiadas em 10/12/2026 à noite (a publicar)

### EQUIPES (7/7)
| Arquivo | Linhas | Nota |
|---|---|---|
| `equipes/ag_as_marias_meninas.py` | 188 | EV3/Pybricks segue-linha PID; primeiras linhas corrompidas na própria página; compile FALHA (erro original) |
| `equipes/ag_crux.md` | — | **Cadastro de equipe com dados pessoais de alunos — SOMENTE LOCAL, NÃO PUBLICAR** |
| `equipes/ag_legiao_espartana.py` | 42 | EV3 bipe/frente/trás/giros; última linha `for in range(2)` sem variável; compile FALHA (erro original) |
| `equipes/ag_polos_opostos.py` | 185 | compile OK |
| `equipes/qi_brillant_mind.md` | — | **Cadastro de equipe com dados pessoais de alunos — SOMENTE LOCAL, NÃO PUBLICAR** |
| `equipes/qi_canarinhos_da_robotica.md` | — | **Cadastro de equipe com dados pessoais de alunos — SOMENTE LOCAL, NÃO PUBLICAR** |
| `equipes/qi_hephaestus.md` | — | **Cadastro de equipe com dados pessoais de alunos — SOMENTE LOCAL, NÃO PUBLICAR** |

### EV3DEV (fragmento + 12 subpáginas + subpáginas descobertas)
| Arquivo | Linhas | Nota |
|---|---|---|
| `ev3dev/ev3dev-fragmento.md` | 4 | Fragmento da página principal; começa no meio de um `else` |
| `ev3dev/1_tela.py` | 31 | compile OK |
| `ev3dev/2_leds.py` | 44 | compile OK |
| `ev3dev/3_bipe.py` | 27 | compile OK |
| `ev3dev/4_movimento.py` | 14 | compile OK |
| `ev3dev/5_sensores.md` | — | Nota curta ("Plano B": PCF8574 = I2C, LM339/74HC14 = não) |
| `ev3dev/5_verificador_de_portas.py` | 70 | compile OK |
| `ev3dev/6_check_portas.py` | 70 | **Idêntico a 5_verificador_de_portas.py** (mesmo código, outro nome) |
| `ev3dev/bateria.md` | 1 | "CARREGADA 100% = 8.26" |
| `ev3dev/funcoes.py` | 91 | compile OK; biblioteca de funções |
| `ev3dev/pid.py` | 228 | `def segue_linha()` sem dois-pontos na página; compile FALHA (erro original) |
| `ev3dev/programas.md` | — | Página vazia (índice) |
| `ev3dev/testes.py` | 233 | compile OK; variante de testes com mapeamento atualizado |

#### 5_SENSORES (3 subpáginas)
| Arquivo | Linhas | Nota |
|---|---|---|
| `ev3dev/5_sensores/5s_coletivo.py` | 67 | compile OK; monitor do sensor-ponte, decodifica EE/E/C/D/DD |
| `ev3dev/5_sensores/5s_individual.py` | 23 | compile OK; diagnóstico bruto do giroscópio |
| `ev3dev/5_sensores/segue_linha.py` | 78 | compile OK; "SEGUE LINHA V8" com sensor-ponte |

#### PROGRAMAS (2 subpáginas)
| Arquivo | Linhas | Nota |
|---|---|---|
| `ev3dev/programas/1_estrutura.py` | 32 | Primeira linha `!/usr/bin/...` sem `#` na página; compile FALHA (erro original) |
| `ev3dev/programas/def.md` | — | Página vazia (índice) |

#### PROGRAMAS/DEF (9 funções, uma por página)
| Arquivo | Linhas | Nota |
|---|---|---|
| `ev3dev/programas/def/beep.py` | 5 | compile OK |
| `ev3dev/programas/def/frente.py` | 4 | compile OK; `mover_frente()` |
| `ev3dev/programas/def/giro_180.py` | 4 | compile OK |
| `ev3dev/programas/def/giro_90_esquerda.py` | 4 | **A página se chama GIRO_90_ESQUERDA mas o código define `giro_90_direita()`**; compile OK |
| `ev3dev/programas/def/leds.py` | 16 | compile OK; 3 funções de LED + `ev3.screen.clear()` |
| `ev3dev/programas/def/obstaculo.py` | 12 | compile OK; desvio de obstáculo (S3 < 60 mm) |
| `ev3dev/programas/def/parar.py` | 4 | compile OK |
| `ev3dev/programas/def/tras.py` | 4 | compile OK; `mover_tras()` |
| `ev3dev/programas/def/vermelho.py` | 26 | compile OK; `vermelho()` com checagem |

### LEGO_SPIKE (4 subpáginas + 1 subpágina de 2026)
| Arquivo | Linhas | Nota |
|---|---|---|
| `lego_spike/2026.py` | 672 | Dois programas colados na página (o 2º começa no meio da linha `time.sleep_ms(50)from hub import light_matrix`); compile FALHA (erro original) |
| `lego_spike/2026_significado.md` | 56 | Guia em prosa "Guia Prático: Entendendo o Código do seu Robô" |
| `lego_spike/harpias.py` | 352 | Programa incompleto na própria página: termina no bloco PRETO_PRETO, sem `runloop.run(main())`; compile OK |
| `lego_spike/kagy.py` | 337 | compile OK; programa assíncrono com `runloop.run(main())` |
| `lego_spike/prata.py` | 317 | Semelhante ao HARPIAS, termina em `time.sleep_ms(50)`, sem `runloop.run(main())`; compile OK |

## Somente local (não publicar)
- `COB_OBJETIVO-links.md` — links da página principal (PROGRAMA e Slide apontam para arquivos no MEGA, inacessíveis; PRATA_PRATA aponta para o Pinterest)
- `PROVA.md` — links por aluno (olimpo.robocup.org.br) + link "PROVA FÍSICA" no Drive
- `equipes/ag_crux.md`, `equipes/qi_brillant_mind.md`, `equipes/qi_canarinhos_da_robotica.md`, `equipes/qi_hephaestus.md` — cadastros de equipe com dados pessoais de alunos

## Contagem
- Arquivos nesta pasta (sem `__pycache__`): 43
- Linhas de código `.py`: 3.615
