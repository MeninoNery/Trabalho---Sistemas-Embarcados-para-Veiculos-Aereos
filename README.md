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
5. [Conclusão](#9-conclusão)
6. [Limitações](#10-limitações)
7. [Como reproduzir, compilar e validar em bancada](#11-como-reproduzir-compilar-e-validar-em-bancada)
8. [Atribuições e referências](#12-atribuições-e-referências)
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

Na primeira versão do código o filtro complementava apenas na saída: o acelerômetro não corrigia o quatérnio, que derivava com o bias do giroscópio.<br>
Assim, uma das alterações foi o erro entre a gravidade medida e a estimada entra na taxa angular antes da integração.*

### 4.1 Convenções 
Corpo x = nariz, y = direita, z = para baixo; Euler ZYX; φ > 0 asa direita desce, θ > 0 nariz sobe, ψ > 0 horário. `gyro_roll/pitch/yaw` são p, q, r. Isso é consistente com o original: ele integra `angle_roll += gyro_roll` e usa `θ̇ = q − rφ`, `φ̇ ≈ p + rθ`, exatamente a linearização da cinemática de Euler. O acelerômetro do firmware mede **força específica** em eixos remapeados pela EEPROM: `x(nariz)=acc_y`, `y(direita)=acc_x`, `z(baixo)=acc_z`. As fórmulas do original (`pitch = asin(acc_y/|a|)`, `roll = −asin(acc_x/|a|)`) só são consistentes com isso, e a simulação confirma: o original, alimentado com acelerômetro gerado nessa convenção, rastreia a verdade; com sinais trocados ele divergiria.

### 4.2 Cinemática
![Cinemática](figura01.png)

O quatérnio (escalar primeiro, corpo→inercial) evita `tan θ` e `1/cos θ`; as taxas de Euler correspondentes (`φ̇ = p + (q sinφ + r cosφ) tanθ`, etc.) são recuperadas por derivação e só divergem em θ = ±90°. Verifiquei numericamente (passo de 0,1 ms) que quatérnio e cinemática de Euler coincidem em φ e θ.

### 4.3 Realimentação do acelerômetro (Mahony)
Gravidade estimada no corpo a partir de **q**, e medida a partir do acelerômetro (unitária, apontando para baixo):

![Cinemática](figura02.png)

**Sinal:** um vetor inercial fixo visto do corpo obedece $\dot{\mathbf v}=-\boldsymbol\omega\times\mathbf v$; para girar **v** em direção a **m** é preciso $\boldsymbol\omega\propto\mathbf m\times\mathbf v$. O teste `test_ahrs.c` confirma: partindo de 30° de erro, o estimador converge para a gravidade medida (e divergiria se o sinal estivesse errado). `|a_z|` assume que o auto-level nunca opera de cabeça para baixo, a mesma hipótese implícita no `asin()` do original.

### 4.4 Discretização e normalização 
![Cinemática](figura03.png)

Após cada passo $\lVert\mathbf q\rVert^2=1+\varepsilon$ com $\varepsilon\approx(\omega\Delta t/2)^2\lesssim3\times10^{-4}$ (até 500 °/s). Em vez de $1/\sqrt{n}$ usa-se um passo de Newton, $\mathbf q\leftarrow\mathbf q\,(3-n)/2$, com erro $\approx\tfrac38\varepsilon^2\approx3\times10^{-8}$ (abaixo do épsilon de `float`). Economiza `sqrt`+divisão ≈ 88 µs por ciclo. **Teste:** 10 min a 250 Hz com taxas aleatórias de até 500 °/s: $\lvert\,\lVert\mathbf q\rVert^2-1\rvert_{max}=7\times10^{-7}$ (com $1/\sqrt n$ exato: $3{,}6\times10^{-7}$).

### 4.5 Escolha dos ganhos
O filtro original corrige 0,0004 do erro a cada 4 ms, ou seja, 0,1 s⁻¹ ⇒ **Kp = 0,1** (τ ≈ 10 s) para comparar maçãs com maçãs. Consequência importante e honesta: com Kp = 0,1 o erro em regime devido a bias do giro é **bias/Kp**, igual ao do filtro original (0,3 °/s ⇒ 3°). O Mahony só elimina isso com **Ki** (§6.2, curva D). A varredura de Kp (Figura 6) mostra o compromisso: bias favorece Kp alto; aceleração linear favorece Kp baixo, com ótimo simulado perto de 0,2. Mantive 0,1 por paridade; o ajuste fino depende de vibração real, que não simulei.

### 4.6 Extração de φ, θ e o que isso significa para *gimbal lock*

![Extração](figura04.png)



**Honestidade técnica:** (i) a integração original em pequenos ângulos **não** tem singularidade (nunca divide por cos θ): ela só perde precisão com ângulos grandes; a singularidade é da cinemática de Euler *completa*. (ii) O quatérnio é livre de singularidade, **mas esta implementação ainda extrai φ e θ em Euler** para alimentar o auto-level e o PID já sintonizados; em θ = ±90° φ e ψ continuam indefinidos (saltos de 180°). (iii) Isso é irrelevante para o envelope deste controlador (setpoint limitado a ≈ 33°, sem *loops*). O ganho real aqui é **precisão do acoplamento em ângulos moderados/grandes e correção em malha fechada**, não imunidade a *gimbal lock*, que exigiria controle por erro de quatérnio (trabalho futuro). Com `AHRS_FAST_LEVEL=1` o ângulo é substituído por $\sin\phi\cos\theta$ e $\sin\theta$: a razão (rápido/exato) é 0,995 em 10°, 0,955 em 30°, 0,897 em (30°, θ=20°); com o stick no fim, a inclinação máxima vai de 32,8° para ≈ 34,9°.


## 5. Conclusão

O quatérnio com correção de Mahony em malha fechada elimina o erro de acoplamento da integração em pequenos ângulos (erro RMS −73% em roll e −80% em pitch numa manobra com yaw dentro do envelope) e, **diferente da primeira entrega**, mantém o acelerômetro corrigindo o estado (B diverge; C/D não). O ganho de rejeição de bias só aparece com Ki.

Além disso, a utilização do microcontrolador Arduino ATmega328P limita o processamento do projeto, porque se trata de uma arquitetura de 8 bits, com clock de 16 MHz e sem unidade de ponto flutuante em hardware. Isso obriga o compilador a emular em software cada operação com números reais. Em medições públicas nesse tipo de chip, uma soma float leva cerca de 8 µs, uma multiplicação cerca de 10 µs e uma divisão cerca de 29 µs. Funções como sin, asin e atan2 custam de 120 a 200 µs cada. Em sistemas de tempo real com período fixo, esse custo consome rapidamente a janela disponível, e qualquer cálculo adicional reduz a margem de segurança até o ponto em que o prazo do ciclo pode ser violado.

As restrições de memória agravam o quadro: são apenas 32 KB de memória flash e 2 KB de SRAM, o que limita o tamanho do programa, o uso de buffers e o registro de dados. Por isso, a otimização aritmética passa a ser uma exigência de projeto. Entre as medidas possíveis estão substituir divisões por multiplicações pelo inverso, evitar funções transcendentais e reduzir a frequência de leituras bloqueantes.
