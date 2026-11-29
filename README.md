**Disciplina:** Sistemas Embarcados para Veículos Aéreos <br><br>
**Integrantes:** <br>· Felipe Oliveira Medeiros - 15698560<br>·
                  Guilherme Nery Oliveira - 15495230<br>·
                  Isabela Floriano - 15554649<br>·
                  Nathália Christine de Paula Araújo - 15650935



## Sumário
1. [Estrutura do repositório](#1-estrutura-do-repositório)
2. [Como o firmware original funciona (o que importa para as mudanças)](#2-como-o-firmware-original-funciona)
3. [Mudanças realizadas](#3-mudanças-realizadas)
4. [Estimação de atitude: quatérnio + Mahony](#4-estimação-de-atitude-quatérnio--mahony)
5. [Failsafe de perda de sinal do rádio](#5-failsafe-de-perda-de-sinal-do-rádio)
6. [Validação](#6-validação)
7. [Análise de processamento no ATmega328P](#7-análise-de-processamento-no-atmega328p)
8. [Análise financeira](#8-análise-financeira)
9. [Conclusão](#9-conclusão)
10. [Limitações](#10-limitações)
11. [Como reproduzir, compilar e validar em bancada](#11-como-reproduzir-compilar-e-validar-em-bancada)
12. [Atribuições e referências](#12-atribuições-e-referências)
- [Apêndice A — Correções à versão anterior do relatório](#apêndice-a--correções-à-versão-anterior-do-relatório)

---

## 1. Estrutura do repositório

```
YMFC-AL_Flight_controller/        <- sketch modificado (+ 2 headers em C puro, incluídos pelo .ino)
  YMFC-AL_Flight_controller.ino   712 linhas; 25 marcações [MOD]; código original preservado em #else
  quat_ahrs.h                     estimador quatérnio + Mahony (testável no PC)
  rc_failsafe.h                   máquina de estados do failsafe (testável no PC)
YMFC-AL_setup/  YMFC-AL_esc_calibrate/   inalterados
referencia_original/            cópia do .ino original (para diff)      alteracoes.diff   diff completo
simulacao/                      ahrs_sim.c · test_ahrs.c · test_failsafe.c · simular.py · figuras_extra.py · resultados.json
custo/                          contar_operacoes.py (contagem de operações do código compilado) · custo_modelo.json
verificacao/                    stubs Arduino/AVR + verificar_sintaxe.sh (64 combinações de chaves)
figuras/                        todas as figuras deste README          extras_simulink/  pacote MATLAB/Simulink (não executado)
rodar_tudo.sh                   reproduz toda a evidência (testes, simulação, figuras, sintaxe, custo)
```

## 2. Como o firmware original funciona

O `Flight_controller` roda um laço de **250 Hz (4000 µs)**. A cada ciclo: (1) calcula atitude (integra o giroscópio como ângulos de Euler em pequenos ângulos, corrige o acoplamento roll↔pitch por yaw com `sin()`, e mistura 0,9996/0,0004 com o ângulo do acelerômetro), (2) calcula setpoints (`stick − 15·ângulo`, `/3`), (3) PID de **taxa angular** nos 3 eixos, (4) mixagem para 4 ESCs com compensação de bateria, (5) espera até 4000 µs, (6) gera os 4 pulsos de ESC por *bit-banging* e, **dentro da janela do pulso**, lê a IMU por I²C (`gyro_signalen()`).

## 3. Mudanças realizadas

Todas as mudanças estão marcadas com `[MOD]` no `.ino`, são **desligáveis por chave** (`#define`, sobrescrevíveis com `-D`) e o código original é preservado em `#else`.

| # | Mudança | Onde | Por que | Chave (padrão) |
|---|---|---|---|---|
| 1 | **Atitude por quatérnio + correção de Mahony em malha fechada** | `quat_ahrs.h`; bloco de atitude do `loop()` | O acoplamento roll↔pitch por yaw passa a ser **exato** (sem `sin()` e sem pequenos ângulos), e o acelerômetro corrige o próprio quatérnio. | `USE_QUATERNION_ATTITUDE` (1) |
| 2 | **Failsafe de rádio** | `rc_failsafe.h`; topo do `loop()`; ISR | Original mantém o último comando para sempre se o link cai (*flyaway*). Novo: rampa do acelerador, desarme, bloqueio de armamento. | `ENABLE_RC_FAILSAFE` (1) |
| 3 | **Robustez** | `receiver_input` `volatile`; leitura atômica (`cli()`/`SREG`); `while` no teste do giroscópio | `int` de 16 bits em AVR de 8 bits são 2 acessos: a ISR podia escrever no meio (leitura "rasgada", glitch de até ±256 µs). A verificação do MPU-6050 era `if`, que não trava nada. | sempre ativo |
| 4 | **Divisões float → multiplicação por constante** | filtro do giro, setpoints (`/3.0`), compensação de bateria | No AVR, divisão `float` ≈ 29 µs e multiplicação ≈ 10 µs. Mesmo resultado numérico (≤ 1 ulp). | `OPTIMIZE_DIVISIONS` (1) |
| 5 | **Auto-level sem trigonometria (opcional)** | `ahrs_get_level_angles_fast()` | Remove `atan2`+`asin` (~350 µs): usa `sin(ângulo)` no lugar do ângulo. Efeito: correção ~5% mais fraca em 30°. Para usar **se o perfilador mostrar folga insuficiente**. | `AHRS_FAST_LEVEL` (0) |
| 6 | **Perfilador do tempo de ciclo** | `loop()`, só com a chave ligada | Transforma o modelo de custo em **medição** na bancada: imprime `busy_max_us` ao desarmar. | `ENABLE_LOOP_PROFILER` (0) |

Ganhos do Mahony: `AHRS_KP = 0,10` (equivale ao filtro complementar original, τ ≈ 10 s) e `AHRS_KI = 0` (paridade).

## 4. Estimação de atitude: quatérnio + Mahony

![arquitetura](figuras/fig_arquitetura.png)

*Figura 1 — (a) a versão da primeira entrega aplicava o filtro complementar só na saída: o acelerômetro nunca corrigia o quatérnio, que derivava com o bias do giroscópio. (b) Proposta: o erro entre a gravidade medida e a estimada entra na taxa angular antes da integração.*

### 4.1 Convenções (extraídas do código original, não assumidas)
Corpo x = nariz, y = direita, z = para baixo; Euler ZYX; φ > 0 asa direita desce, θ > 0 nariz sobe, ψ > 0 horário. `gyro_roll/pitch/yaw` são p, q, r. Isso é consistente com o original: ele integra `angle_roll += gyro_roll` e usa `θ̇ = q − rφ`, `φ̇ ≈ p + rθ`, exatamente a linearização da cinemática de Euler. O acelerômetro do firmware mede **força específica** em eixos remapeados pela EEPROM: `x(nariz)=acc_y`, `y(direita)=acc_x`, `z(baixo)=acc_z`. As fórmulas do original (`pitch = asin(acc_y/|a|)`, `roll = −asin(acc_x/|a|)`) só são consistentes com isso, e a simulação (§6.2) confirma: o original, alimentado com acelerômetro gerado nessa convenção, rastreia a verdade; com sinais trocados ele divergiria.

### 4.2 Cinemática
$$\dot{\mathbf q}=\tfrac12\,\mathbf q\otimes[0,\;p,\;q,\;r]^\top=\tfrac12\,\Omega(\boldsymbol\omega)\,\mathbf q,\qquad
\Omega=\begin{bmatrix}0&-p&-q&-r\\p&0&r&-q\\q&-r&0&p\\r&q&-p&0\end{bmatrix}$$

O quatérnio (escalar primeiro, corpo→inercial) evita `tan θ` e `1/cos θ`; as taxas de Euler correspondentes (`φ̇ = p + (q sinφ + r cosφ) tanθ`, etc.) são recuperadas por derivação e só divergem em θ = ±90°. Verifiquei numericamente (passo de 0,1 ms) que quatérnio e cinemática de Euler coincidem em φ e θ.

### 4.3 Realimentação do acelerômetro (Mahony)
Gravidade estimada no corpo a partir de **q**, e medida a partir do acelerômetro (unitária, apontando para baixo):

$$\mathbf v=\begin{bmatrix}2(q_1q_3-q_0q_2)\\2(q_0q_1+q_2q_3)\\1-2(q_1^2+q_2^2)\end{bmatrix}=\begin{bmatrix}-\sin\theta\\\sin\phi\cos\theta\\\cos\phi\cos\theta\end{bmatrix},\qquad
\mathbf m=\frac{-[a_y,\;a_x,\;|a_z|]^\top}{\lVert\mathbf a\rVert}$$

$$\mathbf e=\mathbf m\times\mathbf v,\qquad \boldsymbol\omega'=\boldsymbol\omega+K_p\,\mathbf e+K_i\!\int\!\mathbf e\,dt$$

**Sinal:** um vetor inercial fixo visto do corpo obedece $\dot{\mathbf v}=-\boldsymbol\omega\times\mathbf v$; para girar **v** em direção a **m** é preciso $\boldsymbol\omega\propto\mathbf m\times\mathbf v$. O teste `test_ahrs.c` confirma: partindo de 30° de erro, o estimador converge para a gravidade medida (e divergiria se o sinal estivesse errado). `|a_z|` assume que o auto-level nunca opera de cabeça para baixo, a mesma hipótese implícita no `asin()` do original.

### 4.4 Discretização e normalização (sem `sqrt` nem divisão)
$$\mathbf q_{k+1}=\mathbf q_k+\tfrac12\,\mathbf q_k\otimes[0,\boldsymbol\omega']\,\Delta t\qquad(\Delta t=4\,\text{ms})$$
Após cada passo $\lVert\mathbf q\rVert^2=1+\varepsilon$ com $\varepsilon\approx(\omega\Delta t/2)^2\lesssim3\times10^{-4}$ (até 500 °/s). Em vez de $1/\sqrt{n}$ usa-se um passo de Newton, $\mathbf q\leftarrow\mathbf q\,(3-n)/2$, com erro $\approx\tfrac38\varepsilon^2\approx3\times10^{-8}$ (abaixo do épsilon de `float`). Economiza `sqrt`+divisão ≈ 88 µs por ciclo. **Teste:** 10 min a 250 Hz com taxas aleatórias de até 500 °/s: $\lvert\,\lVert\mathbf q\rVert^2-1\rvert_{max}=7\times10^{-7}$ (com $1/\sqrt n$ exato: $3{,}6\times10^{-7}$).

### 4.5 Escolha dos ganhos
O filtro original corrige 0,0004 do erro a cada 4 ms, ou seja, 0,1 s⁻¹ ⇒ **Kp = 0,1** (τ ≈ 10 s) para comparar maçãs com maçãs. Consequência importante e honesta: com Kp = 0,1 o erro em regime devido a bias do giro é **bias/Kp**, igual ao do filtro original (0,3 °/s ⇒ 3°). O Mahony só elimina isso com **Ki** (§6.2, curva D). A varredura de Kp (Figura 6) mostra o compromisso: bias favorece Kp alto; aceleração linear favorece Kp baixo, com ótimo simulado perto de 0,2. Mantive 0,1 por paridade; o ajuste fino depende de vibração real, que não simulei.

### 4.6 Extração de φ, θ e o que isso significa para *gimbal lock*
$$\phi=\operatorname{atan2}\!\big(2(q_0q_1+q_2q_3),\,1-2(q_1^2+q_2^2)\big),\qquad\theta=\arcsin\!\big(2(q_0q_2-q_3q_1)\big)$$
**Honestidade técnica:** (i) a integração original em pequenos ângulos **não** tem singularidade (nunca divide por cos θ): ela só perde precisão com ângulos grandes; a singularidade é da cinemática de Euler *completa*. (ii) O quatérnio é livre de singularidade, **mas esta implementação ainda extrai φ e θ em Euler** para alimentar o auto-level e o PID já sintonizados; em θ = ±90° φ e ψ continuam indefinidos (saltos de 180°). (iii) Isso é irrelevante para o envelope deste controlador (setpoint limitado a ≈ 33°, sem *loops*). O ganho real aqui é **precisão do acoplamento em ângulos moderados/grandes e correção em malha fechada**, não imunidade a *gimbal lock*, que exigiria controle por erro de quatérnio (trabalho futuro). Com `AHRS_FAST_LEVEL=1` o ângulo é substituído por $\sin\phi\cos\theta$ e $\sin\theta$: a razão (rápido/exato) é 0,995 em 10°, 0,955 em 30°, 0,897 em (30°, θ=20°); com o stick no fim, a inclinação máxima vai de 32,8° para ≈ 34,9°.

## 5. Failsafe de perda de sinal do rádio

![failsafe](figuras/fig_failsafe.png)

*Figura 2 — Saída do teste `test_failsafe.c` (máquina de estados real em C). Topo: um glitch de 60 ms não aciona. Meio: perda de 500 ms aciona, desce em rampa e devolve o controle ~200 ms após o retorno do sinal. Base: perda total → rampa até o piso → desarme.*

**Projeto.** A ISR conta pulsos **plausíveis** (0,8–2,3 ms) de **qualquer** canal em `rc_pulse_count` (1 byte: incremento só na ISR, leitura atômica no AVR, sem condição de corrida). A cada ciclo, `rcfs_step()` compara o contador: 25 ciclos sem pulso (100 ms) ⇒ failsafe. Em failsafe: roll/pitch/yaw = 1500 (auto-level nivela), acelerador desce em rampa (−1 µs a cada 3 ciclos ≈ 83 µs/s) do último valor até 1100 µs, e após 2 s no piso **desarma** (`start = 0`). Sai do failsafe após 200 ms de sinal bom contínuo.

**Decisões deliberadas (e por quê):**
- **Contar qualquer canal**, não "canal 3": no código os canais são mapeados por *função* via EEPROM, então o acelerador pode estar em qualquer pino.
- **`if(start != 2) start = 0;`** durante o failsafe: forçar yaw = 1500 com throttle baixo completaria a sequência de armamento (`start` 1→2) e **armaria os motores** com o rádio desligado.
- **Posição no `loop()`:** deve ficar no topo, depois do `gyro_signalen()` do ciclo anterior (que recalcula `receiver_input_channel_x` a partir do último pulso) e antes de qualquer uso desses valores; do contrário seria sobrescrito sem efeito.
- **Rampa, não degrau**, e **desarme por tempo**: o original/versão anterior saltava para 1150 µs e nunca desarmava.

**Limitações:** (a) receptores que mantêm o último valor ou emitem valores de failsafe **continuam enviando pulsos**, e então esse método não detecta a perda (nesse caso, configurar o failsafe do próprio receptor); (b) a taxa de rampa e o piso são parâmetros (`RCFS_*`) que dependem do empuxo do veículo e **precisam de ajuste em teste de solo**; "descida controlada" é uma intenção de projeto, não um resultado medido.

## 6. Validação

### 6.1 Testes unitários em C (`rodar_tudo.sh`, etapas 1–2)
O código de `quat_ahrs.h` e `rc_failsafe.h` é C puro e compila no PC com `gcc -Wall -Wextra` (float 32 bits), **o mesmo arquivo que o `.ino` inclui**.

| Teste | Resultado |
|---|---|
| Norma do quatérnio em 10 min, 500 °/s, sem acelerômetro | $\lvert\lVert q\rVert^2-1\rvert_{max}=7\times10^{-7}$ ✔ |
| Sinal da correção: 30° de erro inicial → gravidade medida (roll e pitch) | converge (< 0,05° em 60 s) ✔ |
| Round-trip gravidade → quatérnio → φ, θ | erro < 10⁻³ ° ✔ |
| 90 °/s por 1 s em roll | 90,0° (tol. 0,1°) ✔ |
| Failsafe: glitch 60 ms | não aciona ✔ |
| Failsafe: perda real | aciona 104 ms após o último pulso ✔ |
| Failsafe: recuperação / rampa / desarme | 200 ms / 1500→1100 µs / +2 s ✔ |

### 6.2 Simulação em malha fechada
`simulacao/simular.py` gera uma trajetória de Euler analítica (verdade exata), as taxas do corpo por cinemática inversa, e sensores brutos do MPU-6050 (65,5 LSB/(°/s); 4096 LSB/g) **nas convenções do firmware**, com bias residual e ruído (giro σ = 0,2 °/s, acel σ = 0,03 g). Os estimadores rodam em **C, float32, usando o código do firmware**: **A** = original (réplica linha a linha das linhas de atitude), **B** = quatérnio da primeira entrega (malha aberta), **C** = quatérnio + Mahony (proposta, Kp = 0,1, Ki = 0), **D** = C com Ki = 0,01. Os resultados em C coincidem com uma implementação independente em Python/float64 com diferença máxima de **0,0002°**.

![c1](figuras/fig_erro_cenario1.png)

*Figura 3 — Cenário 1 (hover, bias residual): B (malha aberta) sai da escala; A e C convergem para o mesmo erro de bias; D elimina o bias.*

| Erro RMS roll / pitch [graus] | A original | B malha aberta (v1) | **C Mahony** | **D Mahony + Ki** |
|---|---|---|---|---|
| **1. Hover, bias 0,3/−0,2 °/s** (regime, t > 120 s) | 2,98 / 2,10 | **45,6 / 35,6** ✘ | 2,97 / 2,06 | **0,07 / 0,04** |
| **2. Manobra ≤ 25°, yaw 60 °/s**, sem bias (60 s) | 1,49 / 2,05 | 1,51 / 1,39 | **0,40 / 0,41** | 0,40 / 0,41 |
| **3. Grandes ângulos 55°/45°**, yaw 90 °/s (fora do envelope) | 31,1 / 27,2 | 4,85 / 4,02 | **1,82 / 1,41** | 1,82 / 1,41 |
| **4. Hover + rajadas de aceleração linear** (regime) | 2,49 / 1,33 | 47,3 / 34,6 | 2,50 / 1,29 | **0,63 / 0,96** |

*Nos cenários 2 e 3 usei Ki = 0, por isso D = C ali.*

| Erro máximo [graus] | A | B | C | D |
|---|---|---|---|---|
| Cenário 2 (roll / pitch) | 3,77 / 5,18 | 2,74 / 2,34 | **1,88 / 1,75** | 1,88 / 1,75 |

![c2](figuras/fig_erro_cenario2.png)

*Figura 4 — Cenário 2, manobra dentro do envelope do auto-level com yaw contínuo: o erro de acoplamento do original (A) cai 73% (roll) e 80% (pitch), em RMS, com o quatérnio (C).*

![c4](figuras/fig_erro_cenario4.png) ![kp](figuras/fig_varredura_kp.png)

*Figura 5 (esquerda) — Cenário 4: rajadas de aceleração linear, quando o acelerômetro "mente". Figura 6 (direita) — varredura de Kp com Ki = 0: o erro RMS no cenário 1 cai com Kp; no cenário 4 há um ótimo perto de 0,2.*

**Leitura honesta dos resultados:**
1. **B diverge** (≈ 0,3 °/s × t): confirma o defeito da primeira entrega. Corrigido em C/D.
2. **C ≈ A no cenário 1**: o Mahony **não** supera o complementar original em rejeição de bias com o mesmo Kp (ambos ≈ bias·τ = 3°). A vantagem de C sobre A é a **cinemática** (cenários 2 e 3). A rejeição de bias vem de **D (Ki)**.
3. **Cenário 3 está fora do envelope** do auto-level (≈ ±33°); o original falha ali porque a correção (τ = 10 s) não acompanha. Não o apresento como ganho de uso real, e sim como limite da aproximação.
4. Em **S4**, D é melhor que C (0,63 contra 2,50 de roll), mas **não** fiz varredura de Ki sob perturbações; é uma recomendação a validar, por isso o padrão é Ki = 0.
5. **O que a simulação não tem:** vibração dos motores (ruído do acelerômetro correlacionado com o throttle), aceleração linear em referencial inercial real, saturação dos ESCs, a dinâmica do veículo e do PID. É uma validação do **estimador**, não do voo.

### 6.3 Verificação de sintaxe do sketch inteiro
Não há `avr-gcc` neste ambiente. Compilei o `.ino` completo com `g++ -Wall -Wextra` e **stubs** da API Arduino/AVR (`verificacao/`), nas **64 combinações** das chaves (com e sem `__AVR__`): **0 erros, 0 avisos**. Controle negativo: um identificador trocado de propósito é detectado. **Isso verifica identificadores, tipos e estrutura, não a compilação para AVR** (§6.5).

### 6.4 Evidência de custo
Ver §7 (contagem de operações a partir do assembly do código compilado).

### 6.5 O que NÃO foi validado
| Pendência | Como fechar |
|---|---|
| Compilação para AVR (tamanho de flash/SRAM) | `arduino-cli compile` (sem hardware), §11 |
| Tempo de ciclo real e folga em W alto | perfilador na bancada, hélices **removidas**, §11 |
| Mapeamento real de eixos/sinais (EEPROM do `setup`) no acelerômetro | inclinar a placa e conferir o sinal dos ângulos, §11 |
| Failsafe com o receptor real | desligar o rádio na bancada, §11 |
| Voo | fora do escopo deste trabalho |

## 7. Análise de processamento no ATmega328P

### 7.1 Premissas de custo, **medidas por terceiros** em AVR @ 16 MHz
| Operação | Tempo | Fonte |
|---|---|---|
| `float` soma/sub | 7,9 µs (127 ops/ms) | benchmark ATmega32U4 @ 16 MHz (mesmo núcleo e `libgcc` do 328P) [B1] |
| `float` multiplicação | 10,2 µs (98 ops/ms) | [B1] |
| `float` divisão | 29,4 µs (34 ops/ms) | [B1] |
| `sqrt` / `sin` / `asin` / `atan2` | 58,9 / 120,4 / 149,8 / ~204 µs | Arduino Uno @ 16 MHz [B2] |
| Conversão int/long↔float | 6 µs (**suposição**, não medida) | — |
| `analogRead` | ≈ 104 µs de conversão (13 ciclos de ADC a 125 kHz) + ~8 µs | datasheet ATmega328P |

*Os tempos de [B1] incluem *load/store* `volatile` (levemente pessimistas); adotei **±25% de incerteza**.*

### 7.2 Método
`custo/contar_operacoes.py` compila as variantes do `.ino` para assembly e **conta as instruções de ponto flutuante** do caminho crítico (`loop`, `calculate_pid`, estimador), excluindo `gyro_signalen()` (roda dentro do pulso) e o armamento (executa uma vez). Multiplica pelas premissas acima e soma 0,12 ms (`analogRead` e outros, estimado). As contagens de mul/add/div/sqrt/sin/asin/atan2 independem da arquitetura; conversões podem diferir entre x86 e AVR.

### 7.3 Resultados

![custo](figuras/fig_custo.png)

*Figura 7 — Custo de cálculo estimado por ciclo (contagem de operações do código compilado × tempos medidos em AVR), com barras de erro de ±25% e os limites de C para três larguras de pulso W.*

| Variante | mul | add/sub | div | transc. | **C estimado** | **W máx. tolerável** (faixa ±25%) |
|---|---|---|---|---|---|---|
| **A** original | 33 | 41 | 10 | sqrt, sin, 2·asin | **1,78 ms** | 2225 µs (1781–2668) |
| **B** original + otimiz. de divisão | 38 | 41 | 2 | sqrt, sin, 2·asin | 1,59 ms | 2409 µs (2011–2807) |
| **C** quatérnio, sem otimiz. | 76 | 71 | 9 | sqrt, asin, atan2 | 2,36 ms | 1645 µs (1056–2233) |
| **D** quatérnio + otimiz. (**padrão**) | 81 | 71 | 1 | sqrt, asin, atan2 | **2,17 ms** | **1829 µs** (1286–2372) |
| **E** D + `AHRS_FAST_LEVEL=1` | 85 | 72 | 1 | sqrt | 1,87 ms | 2134 µs (1667–2600) |

**Conclusões:**
1. **O quatérnio custa ≈ +0,4 ms por ciclo** sobre o original (A→D), não os "520 µs" absolutos nem a "margem > 1900 µs" da primeira entrega, que eram estimativas sem base.
2. Substituir divisões por multiplicação **devolve ≈ 0,18 ms** (B e D). Sem isso o quatérnio (C) tende a não caber com W alto.
3. Em W = 1500 µs (hover típico) a janela de cálculo é 2500 µs: utilização estimada A 71%, **D 87%**, E 75%. Em W = 2000 µs (janela de 2000 µs): A 89%, **D 109% (estoura)**, E 93%.
4. **O ATmega328P fica no limite**: o laço já gasta ~70–90% da janela e vira *busy-wait* no resto. Com ±25% de incerteza **só a medição decide**: perfilador na bancada. Regra: se `busy_max_us` > ~3900 µs com throttle alto, ligar `AHRS_FAST_LEVEL=1`.
5. **Memória:** `ahrs_t` = 28 B, `rc_failsafe_t` ≈ 10 B, contador da ISR e flag de LED 2 B ⇒ ≈ +40 B de SRAM (2% dos 2 KB). Flash: **a medir** (`atan2` é nova dependência do `libm`); `ahrs_init_from_gravity` e `ahrs_get_roll_pitch_deg` são `noinline` para não duplicar código trigonométrico.

### 7.4 O que **não cabe** neste hardware
Com folga de 0–0,6 ms por ciclo (A→E), não cabem: filtro de Kalman/EKF (centenas de operações float por passo, > 1 ms), Madgwick com magnetômetro e *parsing* de GPS, nem *logging* contínuo pela serial (≈ 174 µs por caractere a 57600 baud, mais jitter por interrupção nos pulsos dos ESCs). Para isso o caminho é um MCU de 32 bits com FPU (§8.3). Também não aumentei a taxa do laço: a frequência de 250 Hz está embutida nas constantes de tempo (`0,0000611`, ganhos do PID).

## 8. Análise financeira

*Preços coletados em **nov/2026**, em lojas e referências citadas em [P1–P8]; câmbio **R$ 5,87/US$** e **R$ 6,44/€** (fechamento de 18/11/2026; o dólar variou de R$ 5,45 a R$ 5,87 em novembro, ±7%). São valores de **ordem de grandeza**, não cotações.*

### 8.1 Componentes
| Item | Preço (nov/2026) | Observação |
|---|---|---|
| Arduino Uno R3 compatível (ATmega328P) | **R$ 50–170** (típico R$ 80–105) | Uno R4 Minima oficial: R$ 265,59 [P1] |
| MPU-6050 / GY-521 | **R$ 20–26** | [P2] |
| **"Cérebro" do veículo (Uno + IMU)** | **≈ R$ 100–200** (típico R$ 106) | |
| Kit F450 (frame + 4 motores A2212 + 4 ESC 30 A + hélices) | **€ 119 + € 9 frete ≈ R$ 824** antes de impostos | [P3] |
| Bateria LiPo 3S 2200 mAh | **R$ 225–377** | [P4] |
| Controladora 32-bit F405/F722 (já com IMU) | **US$ 30–70** (ex.: US$ 55) | [P5] |

**Tributação de importação** (pessoa física, Remessa Conforme, vigente em nov/2026): até US$ 50, II = 0% e ICMS 17–20%; acima de US$ 50, II = 60% com abatimento de US$ 30, mais ICMS [P6]. Estimativa para uma F405 de US$ 55: II = 0,6·55 − 30 = US$ 3; com ICMS de 17% ≈ US$ 68 ≈ **R$ 400** (ICMS "por dentro" eleva ~5%; fora do programa, 60% sem abatimento: ≈ R$ 600). O kit F450 importado (≈ US$ 140) chegaria a ≈ **R$ 1,3 mil**.

### 8.2 Peso do controlador no custo total
Sem rádio nem carregador (não pesquisados): Uno + IMU ≈ R$ 106; kit ≈ R$ 824 (R$ 1,3 mil importado); LiPo ≈ R$ 233 ⇒ BOM ≈ **R$ 1,16 mil (R$ 1,7 mil importado)**. O "cérebro" pesa **≈ 6–9%** do custo. **O hardware de processamento é a parte mais barata do veículo**; as mudanças deste trabalho têm **custo de hardware zero**; o custo real é **horas de engenharia** e o risco de integração.

### 8.3 Alternativa: migrar para MCU de 32 bits
Trocar Uno + IMU (≈ R$ 106) por uma F405 (≈ R$ 400–600 com impostos) custa **+R$ 290 a +R$ 490 (+17% a +42% do BOM)**. Em troca, a razão medida de tempos entre ESP32 @ 240 MHz e Uno @ 16 MHz em funções float é de ≈ **11× (`sin`), 9× (`asin`), 13× (`sqrt`)** [B2]; para STM32F4 com FPU não medi, mas a ordem de grandeza é a mesma ou melhor. Se o cálculo inteiro (≈ 2,2 ms no Uno) caísse ~10×, liberaria ≈ **2 ms por ciclo**, ou seja, ≈ **R$ 150–250 por ms liberado** (ordem de grandeza, assumindo a razão de 10×). **Custo escondido:** esse ecossistema (Betaflight/INAV/ArduPilot) não é o YMFC-AL; perde-se o objetivo didático de entender e modificar o laço.

### 8.4 Failsafe: valor esperado (ilustrativo)
Custo de hardware: **R$ 0**. Se a probabilidade de perda de enlace for p por voo, a perda evitada esperada é p × (BOM + eventuais danos). Com p = 1% (**hipótese ilustrativa**) e BOM de R$ 1,2–1,7 mil: ≈ **R$ 12–17 por voo** economizados, sem contar risco a pessoas. O benefício é positivo para qualquer p > 0.

### 8.5 Síntese
| Opção | Hardware | Risco técnico | Quando faz sentido |
|---|---|---|---|
| **Ficar no ATmega328P com este trabalho** | R$ 0 | folga de 0–25% (decidir com o perfilador) | didático, 4 motores, auto-level |
| Migrar para F405/F722 | +R$ 290–490 | reescrever/trocar firmware | GPS, telemetria, filtros avançados, baixo risco de *overrun* |

## 9. Conclusão

1. **Atitude.** O quatérnio com correção de Mahony em malha fechada elimina o erro de acoplamento da integração em pequenos ângulos (erro RMS −73% em roll e −80% em pitch numa manobra com yaw dentro do envelope) e, **diferente da primeira entrega**, mantém o acelerômetro corrigindo o estado (B diverge; C/D não). O ganho de rejeição de bias só aparece com Ki.
2. **Segurança.** O failsafe com rampa, desarme e bloqueio de armamento fecha o risco de *flyaway* sem custo de hardware, com as limitações da §5.
3. **Processamento.** Em um ATmega328P **sem FPU a folga é o recurso escasso**: o quatérnio custa ≈ +0,4 ms por ciclo, as otimizações aritméticas devolvem ≈ 0,18 ms e a opção `AHRS_FAST_LEVEL` outros ≈ 0,3 ms. O ponto de operação (W máx. 1,8–2,1 ms) está no limite do que o laço de 250 Hz admite; **a decisão final precisa de medição**, e o perfilador está no código para isso.
4. **Finanças.** O processamento é ≈ 6–9% do custo do veículo; as mudanças custam zero em hardware. Migrar para 32 bits custa +R$ 290–490 (+17–42% do BOM) e só se justifica se o escopo de funções crescer.
5. **Trabalho futuro:** controle por erro de quatérnio (remove a conversão para Euler e o *gimbal lock* de verdade); Ki e Kp ajustados com dados reais de vibração; leitura da bateria sem bloquear (ADC por interrupção, ≈ −0,1 ms); aproximações polinomiais de `atan2`/`asin`; teste de solo do failsafe com cada receptor.

## 10. Limitações
Simulação com ruído e bias *gaussianos/constantes* (sem vibração real, sem a dinâmica do veículo); custo **estimado**, não medido (±25%); não compilado para AVR neste ambiente; mapeamento de sinais dos eixos reais (EEPROM) não testado em hardware; parâmetros do failsafe sem teste de solo; preços e impostos de um instante (nov/2026).

## 11. Como reproduzir, compilar e validar em bancada

**Reproduzir a evidência (qualquer PC com gcc, g++, python3, numpy, matplotlib):**
```bash
bash rodar_tudo.sh        # testes C, simulação, figuras, sintaxe (64 combinações) e modelo de custo
```

**Compilar para AVR (sem hardware) e preencher a tabela abaixo:**
```bash
arduino-cli core install arduino:avr
arduino-cli compile --fqbn arduino:avr:uno YMFC-AL_Flight_controller                                  # padrão (proposta)
arduino-cli compile --fqbn arduino:avr:uno YMFC-AL_Flight_controller \
   --build-property "compiler.cpp.extra_flags=-DUSE_QUATERNION_ATTITUDE=0 -DENABLE_RC_FAILSAFE=0 -DOPTIMIZE_DIVISIONS=0"   # original
```
| Build | Flash (de 32 256 B) | SRAM (de 2 048 B) |
|---|---|---|
| Original (chaves em 0) | **_[preencher]_** | **_[preencher]_** |
| Proposta (padrão) | **_[preencher]_** | **_[preencher]_** |

> Na Arduino IDE, o sketch deve estar em uma pasta com o mesmo nome do `.ino`, com os dois `.h` ao lado.

**Bancada (⚠ HÉLICES REMOVIDAS):**
1. Compile com `-DENABLE_LOOP_PROFILER=1`, arme, varra o throttle de 1100 a 1800 µs, desarme e leia `busy_max_us` e `overruns` na serial. Critério: `busy_max_us` < 4000 µs (o LED do pino 12 acende em > 4050 µs). Se falhar com throttle alto, use `-DAHRS_FAST_LEVEL=1`.
2. Com a placa em bancada, incline em roll e pitch e confira que o sinal dos ângulos acompanha o `Flight_controller` original (mesmo sentido). Se invertido, o mapeamento do `setup` não segue a convenção da §4.1.
3. Desligue o rádio com os motores armados: confirme LED aceso, rampa de ~83 µs/s e desarme em ~2 s após o piso.

## 12. Atribuições e referências

**Código-base e material da disciplina.**
- **YMFC-AL** (*Your Multicopter Flight Controller – Auto-Level*), **Joop Brokking** (brokking.net): firmware original dos três sketches. O aviso de uso do autor (*"THE SOFTWARE IS PROVIDED AS IS…"*) está **preservado** no topo do `.ino`; consulte o site do autor para os termos completos.
- Repositório da disciplina *Trabalho — Sistemas Embarcados para Veículos Aéreos* (código base e enunciado).
- **Angélico, R. A.; Daud Filho, A. C.; Bidinotto, J. H.** *Guia para implementação do controle de estabilização de voo de um quadricóptero utilizando Arduino*, jul/2025 (guia da disciplina).

**Literatura.**
- R. Mahony, T. Hamel, J.-M. Pflimlin, "Nonlinear Complementary Filters on the Special Orthogonal Group," *IEEE Trans. Automatic Control*, vol. 53, no. 5, pp. 1203–1218, 2008. *(filtro de Mahony)*
- S. O. H. Madgwick, *An efficient orientation filter for inertial and inertial/magnetic sensor arrays*, relatório técnico, Univ. de Bristol, 2010.
- J. Diebel, *Representing Attitude: Euler Angles, Unit Quaternions, and Rotation Vectors*, Stanford, 2006.
- J. Solà, *Quaternion kinematics for the error-state Kalman filter*, arXiv:1711.02508, 2017.
- InvenSense, *MPU-6000/MPU-6050 Product Specification*; Microchip, *ATmega328P Datasheet*.

**Medições de desempenho usadas no modelo (§7).**
- [B1] cellularmitosis, *Arduino math timings (Pro Micro / ATmega32U4 @ 16 MHz)*, gist.github.com/cellularmitosis/506c878631f806cfe6f8c76d43b21c11.
- [B2] R. Tillaart, *FastTrig* (tabelas de tempo UNO @ 16 MHz e ESP32), github.com/RobTillaart/FastTrig.

**Preços e regras tributárias (consultados em nov/2026).**
- [P1] Magazine Luiza, busca "placa uno" (clones R$ 50–170; Uno R4 Minima R$ 265,59). [P2] Magazine Luiza, módulo GY-521 (R$ 20,34–25,95).
- [P3] Fruugo, kit F450 + A2212 + ESC 30 A (€ 119 + € 8,99). [P4] Magazine Luiza, baterias LiPo OVONIC 3S 2200 mAh. [P5] rcdrone.top, controladoras F405/F722 (US$ 30–70).
- [P6] DHL, *Remessa Conforme* e Forbes Brasil (set/2026), regras de II e ICMS. [P7] Brasil61, fechamento do dólar em 18/11/2026 (R$ 5,87; euro R$ 6,44). [P8] TecnoBlog (Uno R4 no Brasil).

**Declaração de uso de ferramentas.** Este trabalho foi desenvolvido com assistência do **Claude (Anthropic)** para depuração, simulação e redação. As equações foram verificadas numericamente (§6), as figuras e tabelas são geradas pelos scripts do repositório. *[Confirme que você revisou e compreende o conteúdo, e ajuste esta declaração conforme a política de integridade acadêmica da disciplina.]*

---

## Apêndice A — Correções à versão anterior do relatório

| # | Na versão anterior | Problema | Correção neste trabalho |
|---|---|---|---|
| 1 | Quatérnio + "filtro complementar compatível" | O acelerômetro corrigia só o ângulo de **saída** e nunca o quatérnio ⇒ **malha aberta**, drift de ≈ bias·t (simulado: erro RMS ≈ 46° em regime e pico ≈ 61° em 180 s). | Mahony em malha fechada (§4.3); curva B nas figuras mostra o defeito. |
| 2 | "Gimbal lock" atribuído à integração original | A integração em pequenos ângulos não tem singularidade; a extração final em Euler ainda a tem. | Texto corrigido (§4.6). |
| 3 | Custo ≈ 520 µs e "margem > 1900 µs" | Estimativa manual, sem fonte, com contas inconsistentes (2×`atan2` no texto, 1 no código; I²C somado à janela do pulso). | Contagem de operações do código compilado × tempos medidos (§7): ≈ +0,4 ms, folga no limite; restrição correta `W + C ≤ 4000`. |
| 4 | "Verdade exata" = Euler explícito de 1ª ordem | Tinha erro da mesma ordem do resultado reportado (< 0,4°). | Verdade **analítica** (trajetória prescrita + cinemática inversa). |
| 5 | Validação sem acelerômetro, MATLAB com giro bruto e código C++ com giro filtrado | O defeito nº 1 ficou invisível; MATLAB e C++ não eram consistentes. | Validação em **malha fechada**, executando o próprio código do firmware. |
| 6 | Failsafe: contador no "canal 3", salto para 1150 µs, sem desarme, LED nunca apagava | Canais mapeados por função; risco de armar com yaw forçado a 1500; sem rampa nem desarme. | §5: qualquer canal, bloqueio de armamento, rampa, desarme, LED apagado ao recuperar. |
| 7 | "A simulação comprova a viabilidade temporal" | MATLAB não mede tempo no AVR. | Modelo de custo explícito, perfilador no código e pendência declarada (§6.5, §11). |
| 8 | Redução "> 95%" para roll e pitch juntos | No roll a redução era ≈ 93%. | Tabelas separadas por eixo, RMS e máximo. |
